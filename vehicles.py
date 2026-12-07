from collections import deque
from collections.abc import Sequence
from dataclasses import dataclass, field
from math import isfinite

import impedance
import road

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
    movements: dict[str, int]
    lanes: dict[str, int]
    distance_to_next: float
    incoming_edge: str
    frozen: dict[str, float] = field(default_factory = dict)
    initial_speed: float | None = None  # m/s

    # right after the vehicle is created, these two checks will validate cars
    def __post_init__(self):

        # checks for empty paths
        if not self.path:
            raise ValueError("A vehicle must have at least one intersection on its path.")

        # distance to the next intersection must be non negative
        if self.distance_to_next < 0.0:
            raise ValueError("distance_to_next cannot be negative.")

        if self.initial_speed is not None and (
            not isfinite(self.initial_speed) or self.initial_speed < 0.0):
            raise ValueError("initial_speed must be finite and non-negative.")

        # every intersection i the path needs a movement and a lane
        for intersection_id in self.path:
            if intersection_id not in self.movements:
                raise ValueError(f"Missing movement for intersection {intersection_id}")

            if intersection_id not in self.lanes:
                raise ValueError(f"Missing lane for intersection {intersection_id}")

        # no lane changes
        for current_intersection, next_intersection in zip(self.path, self.path[1:]):
            current_lane = self.lanes[current_intersection]
            next_lane = self.lanes[next_intersection]

            if current_lane != next_lane:
                raise ValueError(f"Vehicle {self.id} changes from lane {current_lane} to lane {next_lane} between {current_intersection} and {next_intersection}.")

        # commited time must belong to an intersection in the path 
        for intersection_id, fixed_time in self.frozen.items():
            if intersection_id not in self.path:
                raise ValueError(f"frozen time for {intersection_id} is not in vehicle {self.id}'s path.")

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
        frozen: dict[str, float] | None = None,
        initial_speed: float | None = None,) -> "Vehicle":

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
        return cls.from_edges(id, edges, lane, distance_to_next, frozen=frozen, initial_speed=initial_speed)

    @classmethod #asks vehicle class to create a vehicle with the given info, needs travelling edge names
    def from_edges(
        cls,
        id: int,
        edges: Sequence[str],
        lane: int,
        distance_to_next: float,
        *,
        frozen: dict[str, float] | None = None,
        initial_speed: float | None = None,) -> "Vehicle":

        """build a vehicle from its current edge and each subsequent outgoing edge."""
        if len(edges) < 2:
            raise ValueError("Specify the current edge and at least one outgoing edge.")
        if lane not in road.lane_ids:
            raise ValueError(f"Invalid lane {lane}. Choose from {road.lane_ids}.")

        path = []
        movements = {}
        for incoming, outgoing in zip(edges, edges[1:]):
            intersection = road.edges[incoming][1]
            if intersection not in road.intersections:
                raise ValueError(f"{incoming} does not end at a scheduling intersection.")
            movements[intersection] = impedance.movement_from_edges(intersection, incoming, outgoing)
            path.append(intersection)

        return cls(
            id=id,
            path=path,
            movements=movements,
            lanes=dict.fromkeys(path, lane),
            distance_to_next=distance_to_next,
            incoming_edge=edges[0],
            frozen=dict(frozen) if frozen is not None else {},
            initial_speed=initial_speed,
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
            (0, ("E2S", "E9S", "E4E","E13E"), 0, 200.0),
            (1, ("E14N", "E5N", "E4E", "E13E"), 0, 450.0),
            (2, ("E7E", "E10E", "E4E", "E13E"), 0, 120.0),
            (3, ("E17W", "E23W", "E5N", "E4E", "E13E"), 0, 305.0),
            (4, ("E1S", "E8E", "E9S", "E4E", "E13E"), 0, 275.0),
            (5, ("E16S", "E3W", "E9S", "E4E", "E13E"), 0, 85.0),
            (6, ("E2S", "E9S", "E4E","E13E"), 0, 250.0),
            (7, ("E15N", "E22E", "E5N", "E4E","E13E"), 0, 105.0),
        )
    
    for vehicle_id, edges, lane, distance in vehicle_entries:
        scenario.add_vehicle(Vehicle.from_edges(vehicle_id, edges, lane, distance))

    return scenario


if __name__ == "__main__":
    for vehicle in build_test_scenario().vehicles:
        print(vehicle)
