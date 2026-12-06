from collections import deque
from dataclasses import dataclass, field

import impedance
import road


def _link(start: str, end: str) -> str:
    """return the directed edge that runs from one intersection to the next."""
    for edge_id, (edge_start, edge_end) in road.edges.items():
        if edge_start == start and edge_end == end:
            return edge_id

    raise ValueError(f"{start} and {end} are not adjacent")


def _shortest_path(start: str, goal: str) -> list[str]:
    """return a shortest list of intersections from start to goal."""
    queue = deque([[start]])
    seen = {start}

    while queue:
        path = queue.popleft()

        if path[-1] == goal:
            return path

        for _edge_id, (edge_start, edge_end) in road.edges.items():
            if edge_start == path[-1] and edge_end in road.intersections and edge_end not in seen:
                seen.add(edge_end)
                queue.append(path + [edge_end])

    raise ValueError(f"no route from {start} to {goal}")


@dataclass
class Vehicle:
    id: int
    path: list[str]
    movements: dict[str, int]
    lanes: dict[str, int]
    distance_to_next: float
    incoming_edge: str
    frozen: dict[str, float] = field(default_factory = dict)

    # right after the vehicle is created, these checks will validate cars
    def __post_init__(self):

        # checks for empty paths
        if not self.path:
            raise ValueError("A vehicle must have at least one intersection on its path.")

        # distance to the next intersection must be non negative
        if self.distance_to_next < 0.0:
            raise ValueError("distance_to_next cannot be negative.")

        # every intersection in the path needs a movement and a lane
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

        # committed time must belong to an intersection in the path
        for intersection_id, fixed_time in self.frozen.items():
            if intersection_id not in self.path:
                raise ValueError(f"frozen time for {intersection_id} is not in vehicle {self.id}'s path.")

    @classmethod
    def from_trip(cls, id: int, entry: str, exit: str, lane: int, distance_to_next: float, path: list[str] | None = None) -> "Vehicle":
        """
        build a vehicle from an entry boundary node to an exit boundary node.

        the movements, lanes, and incoming edge are derived. pass path to choose
        a specific route; otherwise a shortest one is used.
        """
        if path is None:
            path = _shortest_path(
                road.boundary_approaches[entry][0],
                road.boundary_approaches[exit][0],
            )

        incoming_edge = road.entry_edge[entry]

        movements = {}
        edge = incoming_edge

        for index, intersection_id in enumerate(path):
            if index + 1 < len(path):
                outgoing_edge = _link(intersection_id, path[index + 1])
            else:
                outgoing_edge = road.exit_edge[exit]

            movements[intersection_id] = impedance.movement_from_edges(intersection_id, edge, outgoing_edge)
            edge = outgoing_edge

        return cls(
            id = id,
            path = list(path),
            movements = movements,
            lanes = dict.fromkeys(path, lane),
            distance_to_next = distance_to_next,
            incoming_edge = incoming_edge,
        )


@dataclass
class TestScenario:
    vehicles: list[Vehicle] = field(default_factory = list)

    def add_vehicle(self, vehicle: Vehicle) -> None:
        for existing_vehicle in self.vehicles:
            if existing_vehicle.id == vehicle.id: # unique ID requirement
                raise ValueError(f"vehicle ID {vehicle.id} is already in.")

        self.vehicles.append(vehicle)
