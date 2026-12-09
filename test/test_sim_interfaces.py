# Copyright 2026 Minh Nguyen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import asyncio
import re
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import pytest
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Pose
from rdf_utils.models.common import ModelBase
from rdf_utils.models.prov import add_file_entity, resolve_location
from rdflib import Graph, URIRef
from rdflib.namespace import DCTERMS
from scene_dsl.langs import scenex_metamodel
from scene_dsl.rdf.scenex import create_scenex_model_graph
from scene_dsl.rdf_parser.scenex import SceneInstanceModel
from simulation_interfaces.msg import (
    EntityState,
    Result,
    SimulationState,
    SimulatorFeatures,
)
from simulation_interfaces.srv import (
    GetSimulationState,
    GetSimulatorFeatures,
    LoadWorld,
    ResetSimulation,
    SetSimulationState,
    SpawnEntity,
)
from std_msgs.msg import Header

from bdd_exec_ros2.conversions import create_spawn_entity_entries, format_time_msg
from bdd_exec_ros2.executables.mockup_simulation_node import MockupSimulationNode
from bdd_exec_ros2.executables.sim_interface_test import Command, _parse_args
from bdd_exec_ros2.sim_interfaces import (
    SUPPORTED_FORMAT_URIS,
    SimInterface,
    _service_name,
)


class _Future:
    def __init__(self, response):
        self.response = response

    def __await__(self):
        async def done():
            return self.response

        return done().__await__()

    def cancel(self):
        pass


class _Client:
    def __init__(self, response, available=True):
        self.response = response
        self.available = available
        self.requests = []

    def wait_for_service(self, timeout_sec):
        return self.available

    def call_async(self, request):
        self.request = request
        self.requests.append(request)
        response = self.response(request) if callable(self.response) else self.response
        return _Future(response)


class _Node:
    def create_timer(self, timeout, callback):
        return object()

    def destroy_timer(self, timer):
        pass


class _PollingNode:
    def __init__(self):
        self.executor = SimpleNamespace(create_task=asyncio.create_task)
        self.timer = object()
        self.timer_callback = None
        self.destroyed_timers = []

    def create_timer(self, timeout, callback):
        self.timer_period = timeout
        self.timer_callback = callback
        return self.timer

    def destroy_timer(self, timer):
        self.destroyed_timers.append(timer)


def _scene_with_models(models, scene_id="urn:test:scene"):
    return SimpleNamespace(id=scene_id, models=models)


@pytest.fixture
def simulator():
    with (
        patch(
            "bdd_exec_ros2.executables.mockup_simulation_node.Node.__init__",
            return_value=None,
        ),
        patch.object(MockupSimulationNode, "create_service"),
    ):
        return MockupSimulationNode()


def _attach_simulator(interface, simulator):
    for attr, service, handler in (
        ("_sim_feature_srv_client", GetSimulatorFeatures, simulator.get_features),
        ("_get_sim_state_srv_client", GetSimulationState, simulator.get_state),
        ("_set_sim_state_srv_client", SetSimulationState, simulator.set_state),
        ("_load_world_srv_client", LoadWorld, simulator.load_world),
        ("_reset_simulation_srv_client", ResetSimulation, simulator.reset),
        ("_spawn_entity_srv_client", SpawnEntity, simulator.spawn_entity),
    ):
        setattr(
            interface,
            attr,
            _Client(
                lambda request, srv=service, callback=handler: callback(
                    request, srv.Response()
                )
            ),
        )
    interface._sim_features = None
    interface._spawn_entities_srv_client = _Client(None, available=False)


def test_load_world_uses_requested_scene_format(monkeypatch):
    resource = ModelBase(
        node_id=URIRef("urn:test:world"),
        types={SUPPORTED_FORMAT_URIS["usd"]},
    )
    graph = Graph()
    source = add_file_entity(graph, None, "/share/world_pkg/world.usd")
    graph.add((resource.id, DCTERMS.source, source))
    scene = _scene_with_models({resource.id: resource})
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    load_client = _Client(SimpleNamespace(result=result))
    get_state_client = _Client(
        SimpleNamespace(
            result=result,
            state=SimulationState(state=SimulationState.STATE_PLAYING),
        )
    )
    set_state_client = _Client(SimpleNamespace(result=result))
    interface = SimInterface.__new__(SimInterface)
    interface.timeout = 1.0
    interface._node = _Node()
    interface._model_graph = graph
    interface._load_world_srv_client = load_client
    interface._get_sim_state_srv_client = get_state_client
    interface._set_sim_state_srv_client = set_state_client
    interface._sim_features = SimpleNamespace(
        features=[
            SimulatorFeatures.WORLD_LOADING,
            SimulatorFeatures.SIMULATION_STATE_GETTING,
            SimulatorFeatures.SIMULATION_STATE_SETTING,
        ],
        spawn_formats=["usd"],
    )
    path = asyncio.run(interface.load_world(scene))

    assert path == Path("/share/world_pkg/world.usd")
    assert set_state_client.request.state.state == SimulationState.STATE_STOPPED
    assert load_client.request.uri == "/share/world_pkg/world.usd"


def test_load_world_skips_missing_model():
    interface = SimInterface.__new__(SimInterface)
    interface._sim_features = SimpleNamespace(
        features=[SimulatorFeatures.WORLD_LOADING], spawn_formats=["usd"]
    )
    assert asyncio.run(interface.load_world(_scene_with_models({}))) is None


def test_load_world_rejects_ambiguous_models():
    models = {}
    for name in ("first", "second"):
        model = ModelBase(
            node_id=URIRef(f"urn:test:{name}"),
            types={SUPPORTED_FORMAT_URIS["usd"]},
        )
        models[model.id] = model
    interface = SimInterface.__new__(SimInterface)
    interface._sim_features = SimpleNamespace(
        features=[SimulatorFeatures.WORLD_LOADING], spawn_formats=["usd"]
    )
    with pytest.raises(ValueError, match="ambiguous supported scene models"):
        asyncio.run(interface.load_world(_scene_with_models(models)))


def _spawn_interface(features):
    model_path = Path(__file__).parents[1] / "models" / "robbdd" / "lab.scenex"
    model = scenex_metamodel().model_from_file(model_path)
    graph = create_scenex_model_graph(model)
    scene = SceneInstanceModel(model.scene_insts[0].uri, graph)
    interface = SimInterface.__new__(SimInterface)
    interface.timeout = 1.0
    interface._node = _Node()
    interface._logger = SimpleNamespace(warning=lambda message: None)
    interface._model_graph = graph
    interface.world_entity_name = "world"
    interface._sim_features = features
    interface._active_scene_inst_id = None
    return interface, scene


def test_create_spawn_entity_entries_converts_executable_scene_objects():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)

    entries = create_spawn_entity_entries(
        scene,
        interface._model_graph,
        {SUPPORTED_FORMAT_URIS["usd"]},
        world_entity_name="world",
    )
    assert {element_id for element_id, _ in entries} == set(scene.object_models)
    assert any(
        message.entity_resource.uri.startswith("https://") for _, message in entries
    )
    assert all(
        message.initial_pose.header.frame_id == "world" for _, message in entries
    )
    for element_id, message in entries:
        [resource] = scene.object_models[element_id].values()
        source = interface._model_graph.value(resource.id, DCTERMS.source)
        assert message.entity_resource.uri == str(
            resolve_location(interface._model_graph, source)
        )


def test_spawn_rejects_models_without_a_source_file():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    interface._model_graph.remove((None, DCTERMS.source, None))
    with pytest.raises(ValueError, match="source file"):
        create_spawn_entity_entries(
            scene, interface._model_graph, {SUPPORTED_FORMAT_URIS["usd"]}
        )


def test_create_spawn_entity_entries_skips_objects_backed_by_loaded_scene_model():
    interface, scene = _spawn_interface(
        SimpleNamespace(features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"])
    )
    shared_element = next(iter(scene.object_models))
    shared_resource, _, _ = scene.resolve_element_root_frame(
        shared_element, {SUPPORTED_FORMAT_URIS["usd"]}, interface._model_graph
    )
    scene.models[shared_resource.id] = shared_resource

    entries = create_spawn_entity_entries(
        scene,
        interface._model_graph,
        {SUPPORTED_FORMAT_URIS["usd"]},
        world_entity_name="world",
    )

    assert shared_element not in {element_id for element_id, _ in entries}


def test_create_spawn_entity_entries_rejects_missing_configured_world_mapping():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)

    with pytest.raises(ValueError, match="simulation-world"):
        create_spawn_entity_entries(
            scene,
            interface._model_graph,
            {SUPPORTED_FORMAT_URIS["usd"]},
            world_entity_name="simulation-world",
        )


def test_create_spawn_entity_entries_skips_resources_without_mappings(monkeypatch):
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    warnings = []
    monkeypatch.setattr(
        SceneInstanceModel, "resolve_element_root_frame", lambda *_: None
    )

    assert (
        create_spawn_entity_entries(
            scene,
            interface._model_graph,
            {SUPPORTED_FORMAT_URIS["usd"]},
            warn=warnings.append,
        )
        == []
    )
    assert any(
        "has no compatible mapped kinematics resource" in warning
        for warning in warnings
    )


def test_create_spawn_entity_entries_uses_loaded_objects_and_additional_elements():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    selected = URIRef("https://example.test/selected-cube")
    missing = URIRef("https://example.test/missing-cube")
    scene.object_models[selected] = next(iter(scene.object_models.values()))
    warnings = []
    default_elements = set(scene.scene_model.objects) & set(scene.object_models)

    assert {
        element_id
        for element_id, _ in create_spawn_entity_entries(
            scene,
            interface._model_graph,
            {SUPPORTED_FORMAT_URIS["usd"]},
        )
    } == default_elements
    assert (
        len(
            create_spawn_entity_entries(
                scene,
                interface._model_graph,
                {SUPPORTED_FORMAT_URIS["usd"]},
                additional_elements={selected, missing},
                warn=warnings.append,
            )
        )
        == len(default_elements) + 1
    )
    assert any("missing-cube" in warning for warning in warnings)


def test_spawn_entities_uses_legacy_service_when_batch_is_not_advertised(simulator):
    interface, scene = _spawn_interface(None)
    _attach_simulator(interface, simulator)
    spawned = asyncio.run(interface.spawn_entities(scene))
    assert set(spawned) == set(scene.object_models)
    assert set(spawned.values()) == set(simulator.entities)
    assert len(interface._spawn_entity_srv_client.requests) == len(scene.object_models)
    assert not interface._spawn_entities_srv_client.requests

    missing = simulator.spawn_entity(
        SpawnEntity.Request(name="object"), SpawnEntity.Response()
    )
    assert missing.result.result == SpawnEntity.Response.NO_RESOURCE
    name, request = next(iter(simulator.entities.items()))
    rejected = simulator.spawn_entity(request, SpawnEntity.Response())
    assert rejected.result.result == SpawnEntity.Response.NAME_NOT_UNIQUE
    request.allow_renaming = True
    renamed = simulator.spawn_entity(request, SpawnEntity.Response())
    assert renamed.result.result == Result.RESULT_OK
    assert renamed.entity_name != name
    assert len(simulator.entities) == len(spawned) + 1


def test_spawn_entities_prefers_batch_service():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING, SimulatorFeatures.SPAWNING_ENTITIES],
        spawn_formats=["usd"],
    )
    interface, scene = _spawn_interface(features)
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    interface._spawn_entities_srv_client = _Client(
        SimpleNamespace(
            result=result,
            results=[SimpleNamespace(result=result, entity_name="spawned")]
            * len(scene.object_models),
        )
    )
    interface._spawn_entity_srv_client = _Client(None)

    spawned = asyncio.run(interface.spawn_entities(scene))

    assert set(spawned) == set(scene.object_models)
    assert set(spawned.values()) == {"spawned"}
    assert len(interface._spawn_entities_srv_client.requests) == 1
    assert not interface._spawn_entity_srv_client.requests


def test_spawn_entities_rejects_inconsistent_batch_result():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING_ENTITIES], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    ok = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    failed = SimpleNamespace(
        result=Result.RESULT_OPERATION_FAILED, error_message="failed"
    )
    interface._spawn_entities_srv_client = _Client(
        SimpleNamespace(
            result=failed,
            results=[SimpleNamespace(result=ok, entity_name="spawned")]
            * len(scene.object_models),
        )
    )

    with pytest.raises(RuntimeError, match="aggregate result disagrees"):
        asyncio.run(interface.spawn_entities(scene))


def test_spawn_entities_falls_back_when_batch_service_is_unavailable():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING, SimulatorFeatures.SPAWNING_ENTITIES],
        spawn_formats=["usd"],
    )
    interface, scene = _spawn_interface(features)
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    interface._spawn_entities_srv_client = _Client(None, available=False)
    interface._spawn_entity_srv_client = _Client(
        SimpleNamespace(result=result, entity_name="spawned")
    )

    assert len(asyncio.run(interface.spawn_entities(scene))) == len(scene.object_models)
    assert len(interface._spawn_entity_srv_client.requests) == len(scene.object_models)


def test_get_elements_poses_batches_resolved_entities_and_preserves_headers():
    features = SimpleNamespace(
        features=[SimulatorFeatures.ENTITY_STATE_GETTING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    element_ids = list(scene.object_models)
    entities = []
    for element_id in element_ids:
        resolved = scene.resolve_element_root_frame(
            element_id,
            {SUPPORTED_FORMAT_URIS["usd"]},
            interface._model_graph,
        )
        assert resolved is not None and resolved[1].entity is not None
        entities.append(resolved[1].entity)
    states = [
        EntityState(header=Header(frame_id=entity), pose=Pose()) for entity in entities
    ]
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    interface._get_entities_states_srv_client = _Client(
        SimpleNamespace(result=result, entities=entities[::-1], states=states[::-1])
    )

    poses = asyncio.run(interface.get_elements_poses(scene, element_ids))

    assert set(poses) == set(element_ids)
    assert {pose.header.frame_id for pose in poses.values()} == set(entities)
    entity_filter = interface._get_entities_states_srv_client.request.filters.filter
    assert all(re.fullmatch(entity_filter, entity) for entity in entities)
    assert re.fullmatch(entity_filter, "unrequested-entity") is None
    assert len(interface._get_entities_states_srv_client.requests) == 1

    pose = asyncio.run(interface.get_element_pose(scene, element_ids[0]))
    assert pose is not None


def test_get_element_pose_returns_none_when_element_or_entity_is_missing():
    features = SimpleNamespace(
        features=[SimulatorFeatures.ENTITY_STATE_GETTING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    result = SimpleNamespace(result=Result.RESULT_NOT_FOUND, error_message="")
    interface._get_entities_states_srv_client = _Client(SimpleNamespace(result=result))

    assert (
        asyncio.run(
            interface.get_element_pose(scene, URIRef("urn:test:missing-element"))
        )
        is None
    )
    assert not interface._get_entities_states_srv_client.requests

    element_id = next(iter(scene.object_models))
    assert asyncio.run(interface.get_element_pose(scene, element_id)) is None
    assert len(interface._get_entities_states_srv_client.requests) == 1


def test_pose_polling_delivers_snapshots_without_overlapping_requests():
    async def exercise():
        interface = SimInterface.__new__(SimInterface)
        interface._node = _PollingNode()
        interface._logger = SimpleNamespace(warning=lambda message: None)
        scene = object()
        element_ids = {URIRef("urn:test:first"), URIRef("urn:test:second")}
        poses = {element_id: Pose() for element_id in element_ids}
        request_started = asyncio.Event()
        release_request = asyncio.Event()
        calls = []

        async def get_elements_poses(request_scene, request_ids):
            calls.append((request_scene, request_ids))
            request_started.set()
            await release_request.wait()
            return poses

        interface.get_elements_poses = get_elements_poses
        received = []
        frequency = 4.0
        handle = interface.start_pose_polling(
            scene, element_ids, frequency, received.append
        )
        await request_started.wait()

        interface._node.timer_callback()
        await asyncio.sleep(0)
        assert len(calls) == 1

        release_request.set()
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert received == [poses]
        assert calls[0] == (scene, frozenset(element_ids))
        assert interface._node.timer_period == 1.0 / frequency

        handle.cancel()
        interface._node.timer_callback()
        await asyncio.sleep(0)
        assert len(calls) == 1
        assert interface._node.destroyed_timers == [interface._node.timer]

    asyncio.run(exercise())


def test_pose_polling_discards_late_snapshot_and_error_after_cancel():
    async def exercise():
        interface = SimInterface.__new__(SimInterface)
        interface._node = _PollingNode()
        interface._logger = SimpleNamespace(warning=lambda message: None)
        scene = object()
        element_ids = {URIRef("urn:test:element")}
        request_started = asyncio.Event()
        release_request = asyncio.Event()
        outcomes = ["snapshot", RuntimeError("late failure")]
        received = []
        errors = []

        async def get_elements_poses(request_scene, request_ids):
            del request_scene, request_ids
            request_started.set()
            await release_request.wait()
            outcome = outcomes.pop(0)
            if isinstance(outcome, Exception):
                raise outcome
            return {next(iter(element_ids)): Pose()}

        interface.get_elements_poses = get_elements_poses
        handle = interface.start_pose_polling(
            scene, element_ids, 1.0, received.append, errors.append
        )
        await request_started.wait()
        handle.cancel()
        release_request.set()
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert received == []
        assert errors == []

        request_started.clear()
        release_request.clear()
        handle = interface.start_pose_polling(
            scene, element_ids, 1.0, received.append, errors.append
        )
        await request_started.wait()
        handle.cancel()
        release_request.set()
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert received == []
        assert errors == []

    asyncio.run(exercise())


def test_reset_simulation_uses_default_scope_and_stops_playing_simulation():
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    interface = SimInterface.__new__(SimInterface)
    interface.timeout = 1.0
    interface._node = _Node()
    interface._sim_features = SimpleNamespace(
        features=[
            SimulatorFeatures.SIMULATION_RESET,
            SimulatorFeatures.SIMULATION_STATE_GETTING,
            SimulatorFeatures.SIMULATION_STATE_SETTING,
        ]
    )
    interface._reset_simulation_srv_client = _Client(SimpleNamespace(result=result))
    interface._get_sim_state_srv_client = _Client(
        SimpleNamespace(
            result=result,
            state=SimulationState(state=SimulationState.STATE_PLAYING),
        )
    )
    interface._set_sim_state_srv_client = _Client(SimpleNamespace(result=result))

    asyncio.run(interface.reset_simulation())

    assert (
        interface._reset_simulation_srv_client.request.scope
        == ResetSimulation.Request.SCOPE_DEFAULT
    )
    assert (
        interface._set_sim_state_srv_client.request.state.state
        == SimulationState.STATE_STOPPED
    )


def test_reset_simulation_requires_reset_support():
    interface = SimInterface.__new__(SimInterface)
    interface._sim_features = SimpleNamespace(features=[])

    with pytest.raises(RuntimeError, match="does not support resetting"):
        asyncio.run(interface.reset_simulation())


def test_reset_simulation_does_not_stop_an_already_stopped_simulation():
    result = SimpleNamespace(result=Result.RESULT_OK, error_message="")
    interface = SimInterface.__new__(SimInterface)
    interface.timeout = 1.0
    interface._node = _Node()
    interface._sim_features = SimpleNamespace(
        features=[SimulatorFeatures.SIMULATION_RESET]
    )
    interface._reset_simulation_srv_client = _Client(SimpleNamespace(result=result))
    interface.get_sim_state = AsyncMock(
        return_value=SimulationState(state=SimulationState.STATE_STOPPED)
    )
    interface.set_sim_state = AsyncMock(return_value=None)

    asyncio.run(interface.reset_simulation())

    interface.set_sim_state.assert_not_awaited()


def test_setup_scene_loads_then_resets_same_instance(simulator):
    interface, scene = _spawn_interface(None)
    _attach_simulator(interface, simulator)
    samples = Graph()

    first = asyncio.run(interface.setup_scene(scene, sample_g=samples))
    assert set(first) == set(scene.object_models)
    assert set(first.values()) == set(simulator.entities)
    assert simulator.state == SimulationState.STATE_PLAYING
    assert simulator.world_uri
    assert len(interface._load_world_srv_client.requests) == 1
    assert not interface._reset_simulation_srv_client.requests
    for name, request in simulator.entities.items():
        assert name == request.name

    second = asyncio.run(interface.setup_scene(scene, sample_g=samples))
    assert second == first
    assert len(interface._load_world_srv_client.requests) == 1
    assert len(interface._reset_simulation_srv_client.requests) == 1
    assert set(second.values()) == set(simulator.entities)
    assert simulator.state == SimulationState.STATE_PLAYING

    before = (simulator.state, simulator.world_uri, dict(simulator.entities))
    for handler, request, response, expected in (
        (
            simulator.load_world,
            LoadWorld.Request(),
            LoadWorld.Response(),
            LoadWorld.Response.NO_RESOURCE,
        ),
        (
            simulator.set_state,
            SetSimulationState.Request(state=SimulationState(state=255)),
            SetSimulationState.Response(),
            Result.RESULT_FEATURE_UNSUPPORTED,
        ),
        (
            simulator.reset,
            ResetSimulation.Request(scope=ResetSimulation.Request.SCOPE_TIME),
            ResetSimulation.Response(),
            Result.RESULT_FEATURE_UNSUPPORTED,
        ),
    ):
        assert handler(request, response).result.result == expected
        assert (simulator.state, simulator.world_uri, simulator.entities) == before


def test_setup_scene_reloads_changed_instance():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    interface._active_scene_inst_id = URIRef("urn:test:other-scene-instance")
    interface.load_world = AsyncMock(return_value=Path("world.usd"))
    interface.reset_simulation = AsyncMock(return_value=None)
    interface._send_spawn_entries = AsyncMock(return_value={})
    interface.set_sim_state = AsyncMock(return_value=None)

    asyncio.run(interface.setup_scene(scene))

    interface.load_world.assert_awaited_once_with(scene, prov_g=None)
    interface.reset_simulation.assert_not_awaited()
    assert interface._active_scene_inst_id == scene.id
    assert interface.set_sim_state.await_args.args[0].state == (
        SimulationState.STATE_PLAYING
    )


def test_setup_scene_keeps_active_instance_when_loading_fails():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    active_id = URIRef("urn:test:active-scene-instance")
    interface._active_scene_inst_id = active_id
    interface.load_world = AsyncMock(side_effect=RuntimeError("load failed"))
    interface._send_spawn_entries = AsyncMock(return_value={})
    interface.set_sim_state = AsyncMock(return_value=None)

    with pytest.raises(RuntimeError, match="load failed"):
        asyncio.run(interface.setup_scene(scene))

    assert interface._active_scene_inst_id == active_id
    interface._send_spawn_entries.assert_not_awaited()
    interface.set_sim_state.assert_not_awaited()


def test_setup_scene_does_not_play_when_spawning_fails():
    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    interface.load_world = AsyncMock(return_value=Path("world.usd"))
    interface._send_spawn_entries = AsyncMock(side_effect=RuntimeError("spawn failed"))
    interface.set_sim_state = AsyncMock(return_value=None)

    with pytest.raises(RuntimeError, match="spawn failed"):
        asyncio.run(interface.setup_scene(scene))

    interface.set_sim_state.assert_not_awaited()


def test_reset_command_does_not_require_scene_model():
    assert _parse_args(["reset"]).command == Command.RESET


@pytest.mark.parametrize(
    "args",
    [
        ["get-pose", "--scene-model", "scene.scenex"],
        ["get-pose", "--element-id", "scene:element"],
    ],
)
def test_get_pose_command_requires_model_and_element_id(args):
    with pytest.raises(SystemExit):
        _parse_args(args)


def test_service_names_preserve_relative_and_explicit_namespaces():
    assert _service_name("", "spawn_entity") == "spawn_entity"
    assert _service_name("/", "spawn_entity") == "/spawn_entity"
    assert _service_name("/sim/", "spawn_entity") == "/sim/spawn_entity"


def test_format_time_msg_distinguishes_wall_and_sim_time():
    stamp = Time(sec=7_384, nanosec=123_999_999)

    assert format_time_msg(stamp, use_sim_time=True) == "02:03:04.123"
    assert (
        format_time_msg(stamp, use_sim_time=True, num_decimals=9)
        == "02:03:04.123999999"
    )
    assert format_time_msg(Time()) == "1970-01-01 00:00:00.000 UTC"

    for num_decimals in (0, 10):
        with pytest.raises(ValueError, match="between 1 and 9"):
            format_time_msg(stamp, num_decimals=num_decimals)


def test_spawn_conversion_preserves_values_with_sampling_provenance():
    from unittest.mock import patch

    import numpy as np
    from rdf_utils.models.vocab import URI_PROV_EXT_TYPE_GENERALIZATION
    from rdflib import RDF

    features = SimpleNamespace(
        features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"]
    )
    interface, scene = _spawn_interface(features)
    graph = interface._model_graph
    before = set(graph)
    original_rng = np.random.default_rng

    def entries(samples, record_prov=False, *, seed=42):
        with patch(
            "bdd_exec_ros2.conversions.np.random.default_rng",
            side_effect=lambda *args: (
                original_rng(*args) if args else original_rng(seed)
            ),
        ):
            return dict(
                create_spawn_entity_entries(
                    scene,
                    graph,
                    {SUPPORTED_FORMAT_URIS["usd"]},
                    sample_g=samples,
                    prov_g=samples if record_prov else None,
                )
            )

    baseline = entries(None)
    assert entries(None, seed=43) != baseline
    samples = Graph()
    assert entries(samples, True) == baseline
    sampled_values = set(samples)
    assert entries(samples, True) == baseline
    assert set(samples) == sampled_values
    assert set(graph) == before
    activities = set(samples.subjects(RDF.type, URI_PROV_EXT_TYPE_GENERALIZATION))
    assert activities


def test_world_provenance_follows_loads_not_resets(tmp_path, simulator):
    interface, scene = _spawn_interface(None)
    _attach_simulator(interface, simulator)
    world = next(iter(scene.models))
    path = tmp_path / "world.usd"
    path.write_bytes(b"first")
    source = add_file_entity(interface._model_graph, None, path)
    interface._model_graph.set((world, DCTERMS.source, source))
    shared = Graph()
    asyncio.run(interface.setup_scene(scene, world_prov_g=shared))
    first = interface.loaded_world_entity
    original = set(shared)
    path.write_bytes(b"second")
    with patch("bdd_exec_ros2.sim_interfaces.capture_resolved_source_prov") as capture:
        asyncio.run(interface.setup_scene(scene, world_prov_g=shared))
        capture.assert_not_called()
    assert interface.loaded_world_entity == first
    assert set(shared) == original
    request_count = len(interface._load_world_srv_client.requests)
    with pytest.raises(ValueError, match="changed since"):
        asyncio.run(interface.load_world(scene, prov_g=shared))
    assert len(interface._load_world_srv_client.requests) == request_count
    assert set(shared) == original
    path.write_bytes(b"first")
    asyncio.run(interface.load_world(scene, prov_g=shared))
    assert interface.loaded_world_entity == first
    assert set(shared) == original
    request_count = len(interface._load_world_srv_client.requests)
    with (
        patch(
            "bdd_exec_ros2.sim_interfaces.capture_resolved_source_prov",
            side_effect=OSError("cannot read world"),
        ),
        pytest.raises(OSError),
    ):
        asyncio.run(interface.load_world(scene, prov_g=shared))
    assert len(interface._load_world_srv_client.requests) == request_count
    assert set(shared) == original
    assert interface.loaded_world_entity == first
    client = interface._load_world_srv_client
    interface._load_world_srv_client = _Client(
        SimpleNamespace(result=Result(result=Result.RESULT_OPERATION_FAILED))
    )
    with pytest.raises(RuntimeError, match="load_world failed"):
        asyncio.run(interface.load_world(scene, prov_g=shared))
    assert set(shared) == original
    assert interface.loaded_world_entity == first
    interface._load_world_srv_client = client
    asyncio.run(interface.load_world(scene))
    assert interface.loaded_world_entity is None


@pytest.mark.parametrize(
    "mode", ["none", "samples", "provenance", "separate", "shared"]
)
def test_spawn_sampling_selects_one_destination(mode):
    from rdf_utils.models.vocab import URI_PROV_EXT_TYPE_GENERALIZATION
    from rdflib import RDF

    interface, scene = _spawn_interface(
        SimpleNamespace(features=[SimulatorFeatures.SPAWNING], spawn_formats=["usd"])
    )
    samples, provenance = Graph(), Graph()
    sample_g = samples if mode in ("samples", "separate", "shared") else None
    prov_g = (
        samples
        if mode == "shared"
        else (provenance if mode in ("provenance", "separate") else None)
    )

    def entries():
        return dict(
            create_spawn_entity_entries(
                scene,
                interface._model_graph,
                {SUPPORTED_FORMAT_URIS["usd"]},
                sample_g=sample_g,
                prov_g=prov_g,
            )
        )

    first = entries()
    destination = sample_g if sample_g is not None else prov_g
    if destination is not None:
        assert len(destination)
        before = set(destination)
        with patch(
            "rdf_utils.models.geom_coord.sample_from_distrib",
            side_effect=AssertionError("cached samples must not be redrawn"),
        ):
            assert entries().keys() == first.keys()
        assert set(destination) == before
        activities = list(
            destination.subjects(RDF.type, URI_PROV_EXT_TYPE_GENERALIZATION)
        )
        assert bool(activities) == (prov_g is not None)
    if mode == "separate":
        assert not list(provenance.subjects(RDF.type, URI_PROV_EXT_TYPE_GENERALIZATION))
        assert not set(samples) & set(provenance)
    if mode == "none":
        assert not len(samples) and not len(provenance)


@pytest.mark.parametrize("missing", ["source", "location"])
def test_load_reports_missing_world_source_metadata(missing):
    interface, scene = _spawn_interface(
        SimpleNamespace(
            features=[SimulatorFeatures.WORLD_LOADING], spawn_formats=["usd"]
        )
    )
    world = next(iter(scene.models))
    interface._model_graph.remove((world, DCTERMS.source, None))
    if missing == "location":
        interface._model_graph.add(
            (world, DCTERMS.source, URIRef("urn:test:world-file"))
        )
    with pytest.raises(ValueError, match="has no located source file"):
        asyncio.run(interface.load_world(scene, prov_g=Graph()))
