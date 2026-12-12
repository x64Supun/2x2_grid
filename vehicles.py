from collections import Counter, deque
from collections.abc import Sequence
from dataclasses import dataclass, field
from math import isfinite

import impedance
import road

VisitKey = str | tuple[str, int]


def route_visit_keys(
    path: Sequence[str], visit_keys: Sequence[VisitKey] | None = None
) -> list[VisitKey]:
    """Number repeated visits, or validate the keys carried over from a prior route."""
    if not path:
        raise ValueError("A vehicle must have at least one intersection on its path.")

    counts = Counter(path)
    if visit_keys is None:
        occurrences = Counter()
        keys = []
        for intersection_id in path:
            occurrences[intersection_id] += 1
            if counts[intersection_id] == 1:
                keys.append(intersection_id)
            else:
                keys.append((intersection_id, occurrences[intersection_id]))
        return keys

    keys = list(visit_keys)
    if len(keys) != len(path):
        raise ValueError("Each stop on the path must have a visit key.")
    for intersection_id, key in zip(path, keys):
        if isinstance(key, str):
            if key != intersection_id:
                raise ValueError(f"Invalid visit key {key!r} for {intersection_id}.")
        elif (
            not isinstance(key, tuple)
            or len(key) != 2
            or key[0] != intersection_id
            or type(key[1]) is not int
            or key[1] < 1
        ):
            raise ValueError(f"Invalid visit key {key!r} for {intersection_id}.")
    if len(set(keys)) != len(keys):
        raise ValueError("Visit keys must be unique within a vehicle's route.")
    return keys


# returns the connecting edge between two intersection + direction matters
# ex: _link(I8, I3) -> E5N
def _link(start: str, end: str) -> str:
    for edge_id, (edge_start, edge_end) in road.edges.items():
        if edge_start == start and edge_end == end:
            return edge_id
    raise ValueError(f"No directed road from {start} to {end}.")

# given a starting intersection and a destination, rturns the shortest path with the fewest links
# ex: _shortest_path(I1, I5) -> [I1, I2, I5]
def _shortest_path(start: str, goal: str) -> list[str]:
    queue = deque([[start]])
    seen = {start}
    while queue:
        path = queue.popleft()
        intersection = path[-1]
        if intersection == goal:
            return path

        for edge_start, edge_end in road.edges.values():
            if edge_start == intersection and edge_end in road.intersections and edge_end not in seen:
                seen.add(edge_end)
                queue.append(path + [edge_end])

    raise ValueError(f"No route from {start} to {goal}.")


@dataclass
class Vehicle: # defines what information a vehicle has (attributes of vehicle)
    id: int
    path: list[str]
    movements: dict[VisitKey, int]
    lanes: dict[VisitKey, int]
    distance_to_next: float
    incoming_edge: str
    frozen: dict[VisitKey, float] = field(default_factory = dict)
    initial_speed: float | None = None  # m/s
    visit_keys: list[VisitKey] | None = None

    # right after the vehicle is created, these two checks will validate cars
    def __post_init__(self):

        self.visit_keys = route_visit_keys(self.path, self.visit_keys)

        # distance to the next intersection must be non negative
        if self.distance_to_next < 0.0:
            raise ValueError("distance_to_next cannot be negative.")

        if self.initial_speed is not None and (
            not isfinite(self.initial_speed) or self.initial_speed < 0.0):
            raise ValueError("initial_speed must be finite and non-negative.")

        # Each visit needs a movement and a lane.
        for visit_key in self.visit_keys:
            if visit_key not in self.movements:
                raise ValueError(f"Missing movement for visit {visit_key}")

            if visit_key not in self.lanes:
                raise ValueError(f"Missing lane for visit {visit_key}")

        # No lane changes.
        for current_visit, next_visit in zip(self.visit_keys, self.visit_keys[1:]):
            current_lane = self.lanes[current_visit]
            next_lane = self.lanes[next_visit]
            if current_lane != next_lane:
                raise ValueError(
                    f"Vehicle {self.id} changes from lane {current_lane} to lane {next_lane} "
                    f"between {current_visit} and {next_visit}."
                )

        for visit_key in self.frozen:
            if visit_key not in self.visit_keys:
                raise ValueError(f"Frozen time for visit {visit_key!r} is not in vehicle {self.id}'s visit keys.")

    @classmethod #asks vehicle class to create a vehicle with the given info, needs starting vertex names
    def from_trip(
        cls,
        id: int,
        entry: str,
        exit: str,
        lane: int,
        distance_to_next: float,
        path: list[str] | None = None,
        *,
        frozen: dict[VisitKey, float] | None = None,
        initial_speed: float | None = None,
        visit_keys: Sequence[VisitKey] | None = None,
    ) -> "Vehicle":

        """build a boundary-to-boundary vehicle, with an optional custom path."""
        incoming_edge = road.entry_edge[entry]
        exit_edge = road.exit_edge[exit]
        start = road.edges[incoming_edge][1]
        goal = road.edges[exit_edge][0]
        if path is None:
            path = _shortest_path(start, goal)
        elif not path or path[0] != start or path[-1] != goal:
            raise ValueError(f"Path must start at {start} and end at {goal}.")

        edges = [incoming_edge]
        edges.extend(_link(current, following) for current, following in zip(path, path[1:]))
        edges.append(exit_edge)
        return cls.from_edges(
            id, edges, lane, distance_to_next,
            frozen=frozen, initial_speed=initial_speed, visit_keys=visit_keys,
        )

    @classmethod #asks vehicle class to create a vehicle with the given info, needs travelling edge names
    def from_edges(
        cls,
        id: int,
        edges: Sequence[str],
        lane: int,
        distance_to_next: float,
        *,
        frozen: dict[VisitKey, float] | None = None,
        initial_speed: float | None = None,
        visit_keys: Sequence[VisitKey] | None = None,
    ) -> "Vehicle":

        """Build a vehicle from its current edge and subsequent outgoing edges.

        When trimming a route for a later solve, pass the surviving visit keys
        so a commitment keeps its original visit number.
        """
        if len(edges) < 2:
            raise ValueError("Specify the current edge and at least one outgoing edge.")
        if lane not in road.lane_ids:
            raise ValueError(f"Invalid lane {lane}. Choose from {road.lane_ids}.")

        path = []
        movement_ids = []
        for incoming, outgoing in zip(edges, edges[1:]):
            intersection = road.edges[incoming][1]
            if intersection not in road.intersections:
                raise ValueError(f"{incoming} does not end at a scheduling intersection.")
            movement_ids.append(impedance.movement_from_edges(intersection, incoming, outgoing))
            path.append(intersection)

        keys = route_visit_keys(path, visit_keys)
        return cls(
            id=id,
            path=path,
            movements=dict(zip(keys, movement_ids)),
            lanes=dict.fromkeys(keys, lane),
            distance_to_next=distance_to_next,
            incoming_edge=edges[0],
            frozen=dict(frozen) if frozen is not None else {},
            initial_speed=initial_speed,
            visit_keys=keys,
        )


@dataclass # holds all the cars in one run
class TestScenario:
    vehicles: list[Vehicle] = field(default_factory = list)

    def add_vehicle(self, vehicle: Vehicle) -> None:
        for existing_vehicle in self.vehicles:
            if existing_vehicle.id == vehicle.id: # unique ID requirement
                raise ValueError(f"vehicle ID {vehicle.id} is already in.")

        self.vehicles.append(vehicle)


def build_test_scenario() -> TestScenario:
    """test cases"""
    scenario = TestScenario()

    # vehicle ID, directed edges, lane ID, and distance to the first stop bar (m).
    vehicle_entries = (
            (0, ("E1S", "E11S", "E6S", "E15S"), 0, 305.0, None),
            (1, ("E19E", "E15S"), 0, 1000.0, None),
            (2, ("E7E", "E6S", "E15S"), 0, 500.0, None),
            (3, ("E19E", "E15S"), 0, 1050.0, None),
            (4, ("E1S", "E11S", "E6S", "E15S"), 0, 355.0, None),
            (5, ("E7E", "E6S", "E15S"), 0, 540.0, None),
            (6, ("E1S", "E11S", "E6S", "E15S"), 0, 390.0, None),
            (7, ("E11S", "E6S", "E15S"), 0, 100.0, None)
        )
    
    for vehicle_id, edges, lane, distance, frozen in vehicle_entries:
        scenario.add_vehicle(Vehicle.from_edges(vehicle_id, edges, lane, distance, frozen = frozen))
    return scenario


if __name__ == "__main__":
    for vehicle in build_test_scenario().vehicles:
        print(vehicle)
