from gurobipy import GRB, Model, quicksum
from collections import defaultdict
from dataclasses import dataclass
from itertools import combinations


import impedance
import settings
import road
import gurobipy as gp
from vehicles import VisitKey, route_visit_keys

"""
what this does:

vehicle data + current time + current edge speeds 
                        |
calculate crossing speeds and impedance matrices
                        |
create arrival time decision variables
                        |
add travel, ordering, separation, and frozen time constraints
                        |
minimize the sum of arrival times
                        |
return the schedule
"""






def vehicle_lane_movement(vehicle: dict, intersection_id: VisitKey) -> tuple[int, int, int]:
    """Return the lane movement for a visit key or an unambiguous intersection ID."""
    movement_id = vehicle["movements"][intersection_id]
    lane_id = vehicle["lanes"][intersection_id]

    lane_movement = (movement_id, lane_id, lane_id)

    if lane_movement not in road.lane_movements:
        raise ValueError(f"Vehicle {vehicle['id']} has invalid lane movement {lane_movement} at {intersection_id}")

    return lane_movement




@dataclass(frozen=True)
class _RouteVisit:
    index: int
    key: VisitKey
    intersection_id: str
    incoming_edge: str
    lane_movement: tuple[int, int, int]


def _vehicle_visits(vehicle: dict) -> list[_RouteVisit]:
    path = vehicle["path"]
    keys = route_visit_keys(path, vehicle.get("visit_keys"))
    incoming_edge = vehicle["incoming_edge"]
    visits = []

    for index, (intersection_id, visit_key) in enumerate(zip(path, keys)):
        lane_movement = vehicle_lane_movement(vehicle, visit_key)
        movement_id = lane_movement[0]
        expected_incoming_edge = road.incoming_edge[intersection_id][road.origins[movement_id]]
        if incoming_edge != expected_incoming_edge:
            raise ValueError(
                f"Vehicle {vehicle['id']} arrives at {intersection_id} on {incoming_edge}, "
                f"but movement {movement_id} at visit {visit_key!r} requires {expected_incoming_edge}."
            )

        visits.append(_RouteVisit(index, visit_key, intersection_id, incoming_edge, lane_movement))
        if index < len(path) - 1:
            next_intersection = path[index + 1]
            outgoing_edge = impedance.downstream_edge(intersection_id, movement_id)
            if road.edges[outgoing_edge][1] != next_intersection:
                raise ValueError(
                    f"Vehicle {vehicle['id']}: movement {movement_id} at {visit_key!r} "
                    f"goes along {outgoing_edge}, not toward {next_intersection}."
                )
            incoming_edge = outgoing_edge

    return visits


def validate_vehicle_route(vehicle: dict) -> None:
    _vehicle_visits(vehicle)


def _visit_label(key: VisitKey) -> str:
    if isinstance(key, str):
        return key
    return f"{key[0]}_visit{key[1]}"


def _order_label(visit_i: _RouteVisit, visit_k: _RouteVisit) -> str:
    if isinstance(visit_i.key, str) and isinstance(visit_k.key, str):
        return visit_i.intersection_id
    return f"{_visit_label(visit_i.key)}_{_visit_label(visit_k.key)}"


def _vehicle_label(vehicle_id: int, visit_key: VisitKey) -> str:
    if isinstance(visit_key, str):
        return f"vehicle {vehicle_id}"
    return f"vehicle {vehicle_id} (visit {visit_key[1]})"


"""
vehicles: a list describing the vehicles being scheduled
return type = {vehicle_id: {visit_key: scheduled_arrival_time}}

vehicle format
{
id: vehicle unique id,
path: remaining physical intersections in travel order,
visit_keys: optional keys for those visits in travel order,
movements: numeric movement at each visit,
distance_to_next: distance to the next intersection,
incoming_edge: the edge vehicle is currently in,
frozen: arrival times that must remain fixed
lanes: lanes used at each visit
}
ex:
{
    "id": 0,
    "path": ["I1", "I2"],
    "movements": {"I1": 0, "I2": 0},
    "lanes": {"I1": 0, "I2": 0},
    "distance_to_next": 120.0,
    "incoming_edge": "E0E",
    "frozen": {}, ex: {"I1": 10.0}
}
"""
def schedule_arrivals(
    vehicles: list[dict], t_now: float, edge_lane_speeds: dict[tuple[str, int], float]
) -> dict[int, dict[VisitKey, float]]:
    """Schedule remaining visits. Unique stops can still use their intersection IDs."""
    if not vehicles:
        return {}

    visits_by_vehicle = {}
    visits_by_intersection = {}
    for vehicle in vehicles:
        vehicle_id = vehicle["id"]
        visits = _vehicle_visits(vehicle)
        visits_by_vehicle[vehicle_id] = visits
        visits_at = defaultdict(list)
        for visit in visits:
            visits_at[visit.intersection_id].append(visit)
        visits_by_intersection[vehicle_id] = visits_at

        # Lane changes are not allowed between scheduled visits.
        for current_visit, next_visit in zip(visits, visits[1:]):
            current_lane = current_visit.lane_movement[2]
            next_lane = next_visit.lane_movement[1]
            if current_lane != next_lane:
                raise ValueError(
                    f"Vehicle {vehicle_id} changes from lane {current_lane} to lane {next_lane} "
                    f"between {current_visit.key} and {next_visit.key}."
                )

        valid_keys = {visit.key for visit in visits}
        for visit_key in vehicle.get("frozen", {}):
            if visit_key not in valid_keys:
                raise ValueError(f"Frozen time for visit {visit_key!r} is not in vehicle {vehicle_id}'s visit keys.")

    crossing_speeds = impedance.network_lane_movement_speeds(edge_lane_speeds)
    impedances = impedance.update_lane_impedances(edge_lane_speeds)
    model = gp.Model("arrival_scheduler")
    T = {}
    order = {}  # One binary per pair and first matched visit on a consecutively shared lane.
    intersection_order = {}

    for vehicle_id, visits in visits_by_vehicle.items():
        for visit in visits:
            T[vehicle_id, visit.key] = model.addVar(
                lb=0.0, vtype=GRB.CONTINUOUS, name=f"T_{vehicle_id}_{_visit_label(visit.key)}"
            )

    for vehicle in vehicles:
        vehicle_id = vehicle["id"]
        next_visit = visits_by_vehicle[vehicle_id][0]
        frozen_times = vehicle.get("frozen", {})

        # Constraint 1: Earliest arrival at the next intersection.
        if next_visit.key not in frozen_times:
            """
            movement_id, incoming_lane, _outgoing_lane = next_visit.lane_movement
            approach = road.origins[movement_id]
            arrival_delay = settings.arrival_buffer[next_visit.intersection_id][approach][incoming_lane]
            """
            earliest_arrival = t_now + vehicle["distance_to_next"] / settings.v_f
            model.addConstr(
                T[vehicle_id, next_visit.key] >= earliest_arrival,
                name=f"earliest_{vehicle_id}_{_visit_label(next_visit.key)}",
            )

        """
        when this is implemented as a rolling optimization,

        read vehicle's position
        if vehicle_id in freeze_zone:
            if previous_schedule is True:
                schedule[vehicle_id][visit_key] = already existing scheduled time
        """
        # Constraint 2: Retain the committed arrival time for that visit.
        for visit_key, fixed_time in frozen_times.items():
            model.addConstr(
                T[vehicle_id, visit_key] == fixed_time,
                name=f"frozen_{vehicle_id}_{_visit_label(visit_key)}",
            )

    # Constraint 3: Minimum travel time between consecutive stop bars.
    for vehicle_id, visits in visits_by_vehicle.items():
        for current_visit, next_visit in zip(visits, visits[1:]):
            lane_movement = current_visit.lane_movement
            movement_id, incoming_lane, _outgoing_lane = lane_movement
            junction_distance = road.lane_junction_distance(movement_id, incoming_lane)
            crossing_speed = crossing_speeds[current_visit.intersection_id][lane_movement]
            travel_time = junction_distance / crossing_speed + settings.link_m / settings.v_f
            model.addConstr(
                T[vehicle_id, next_visit.key] >= T[vehicle_id, current_visit.key] + travel_time,
                name=f"travel_{vehicle_id}_{_visit_label(current_visit.key)}_{_visit_label(next_visit.key)}",
            )

    for vehicle_i, vehicle_k in combinations(vehicles, 2):
        vehicle_i_id, vehicle_k_id = vehicle_i["id"], vehicle_k["id"]
        path_i = visits_by_vehicle[vehicle_i_id]
        path_k = visits_by_vehicle[vehicle_k_id]
        fixed_order = {}
        order_start = {}

        # Two different visits to the same intersection can meet different vehicles.
        for visit_i in path_i:
            intersection_id = visit_i.intersection_id
            for visit_k in visits_by_intersection[vehicle_k_id].get(intersection_id, ()):
                pair = visit_i.index, visit_k.index
                same_lane = (
                    visit_i.incoming_edge == visit_k.incoming_edge
                    and visit_i.lane_movement[1] == visit_k.lane_movement[1]
                )
                if same_lane and visit_i.index > 0 and visit_k.index > 0:
                    # Both came over the same lane from the previous stop bar.
                    first_pair = order_start[visit_i.index - 1, visit_k.index - 1]
                else:
                    first_pair = pair
                order_start[pair] = first_pair

                time_i = T[vehicle_i_id, visit_i.key]
                time_k = T[vehicle_k_id, visit_k.key]
                # Constraint 4: Fixed order for vehicles occupying the same lane.
                if same_lane and visit_i.index == 0 and visit_k.index == 0:
                    distance_i = vehicle_i["distance_to_next"]
                    distance_k = vehicle_k["distance_to_next"]
                    if abs(distance_i - distance_k) <= settings.length_veh:
                        raise ValueError(
                            f"Vehicles {vehicle_i_id} and {vehicle_k_id} are less than one vehicle length apart."
                        )
                    i_leads = distance_i < distance_k
                    fixed_order[first_pair] = int(i_leads)
                    leader_id, follower_id = (vehicle_i_id, vehicle_k_id) if i_leads else (vehicle_k_id, vehicle_i_id)
                    leader_time, follower_time = (time_i, time_k) if i_leads else (time_k, time_i)
                    model.addConstr(
                        leader_time <= follower_time,
                        name=f"lane_order_{leader_id}_{follower_id}_{_order_label(visit_i, visit_k)}",
                    )
                elif same_lane and (visit_i.index == 0 or visit_k.index == 0):
                    # The vehicle already on the lane leads this future traversal.
                    fixed_order[first_pair] = int(visit_i.index == 0)

                matrix = impedances[intersection_id]
                gap_i_k = matrix[visit_i.lane_movement][visit_k.lane_movement]
                gap_k_i = matrix[visit_k.lane_movement][visit_i.lane_movement]
                i_before_k = time_k >= time_i + gap_i_k
                k_before_i = time_i >= time_k + gap_k_i

                if first_pair in fixed_order:
                    model.addConstr(i_before_k if fixed_order[first_pair] == 1 else k_before_i)
                    continue

                order_key = (vehicle_i_id, vehicle_k_id, *first_pair)
                if order_key not in order:
                    first_label = _order_label(path_i[first_pair[0]], path_k[first_pair[1]])
                    order[order_key] = model.addVar(
                        vtype=GRB.BINARY, name=f"order_{vehicle_i_id}_{vehicle_k_id}_{first_label}"
                    )

                i_first = order[order_key]
                intersection_order[(vehicle_i_id, vehicle_k_id, *pair)] = i_first

                # Constraint 5: Separation in either candidate crossing order.
                label = _order_label(visit_i, visit_k)
                model.addConstr(
                    (i_first == 1) >> i_before_k, name=f"i_first_{vehicle_i_id}_{vehicle_k_id}_{label}"
                )
                model.addConstr(
                    (i_first == 0) >> k_before_i, name=f"k_first_{vehicle_i_id}_{vehicle_k_id}_{label}"
                )

    model.setObjective(gp.quicksum(T.values()), GRB.MINIMIZE)
    print(f"Total number of binary decision variables created: {len(order)}")
    model.optimize()
    if model.status != GRB.OPTIMAL:
        raise RuntimeError(f"No optimal solution found. Status: {model.status}")

    print("\nBinary order decisions:")
    for (vehicle_i_id, vehicle_k_id, i_index, k_index), variable in sorted(intersection_order.items()):
        visit_i = visits_by_vehicle[vehicle_i_id][i_index]
        visit_k = visits_by_vehicle[vehicle_k_id][k_index]
        value = int(round(variable.X))
        first = _vehicle_label(vehicle_i_id, visit_i.key)
        second = _vehicle_label(vehicle_k_id, visit_k.key)
        if value == 0:
            first, second = second, first
        print(f"{variable.VarName} = {value} -> {first} before {second} at {visit_i.intersection_id}")

    return {
        vehicle_id: {visit.key: T[vehicle_id, visit.key].X for visit in visits}
        for vehicle_id, visits in visits_by_vehicle.items()
    }


if __name__ == "__main__":
    from dataclasses import asdict

    from vehicles import build_test_scenario

    edge_lane_speeds = impedance.default_edge_lane_speeds()
    impedances = impedance.update_lane_impedances(edge_lane_speeds)

    scenario = build_test_scenario()
    vehicles = [asdict(vehicle) for vehicle in scenario.vehicles]

    #vehicles = vehicles[:6]

    """calculates impedance values for a pair of vehicles at a given intersection
    
    first_id, second_id = 0, 4
    vehicles_by_id = {vehicle["id"]: vehicle for vehicle in vehicles}
    first_vehicle = vehicles_by_id[first_id]
    second_vehicle = vehicles_by_id[second_id]

    for first in _vehicle_visits(first_vehicle):
        for second in _vehicle_visits(second_vehicle):
            if first.intersection_id != second.intersection_id:
                continue

            matrix = impedances[first.intersection_id]
            gap_first_second = matrix[first.lane_movement][second.lane_movement]
            gap_second_first = matrix[second.lane_movement][first.lane_movement]

            print(f"\nAt {first.intersection_id}:")
            print(f"{_vehicle_label(first_id, first.key)} before {_vehicle_label(second_id, second.key)}: {gap_first_second:.3f} s")
            print(f"{_vehicle_label(second_id, second.key)} before {_vehicle_label(first_id, first.key)}: {gap_second_first:.3f} s")
    """

    schedule = schedule_arrivals(vehicles=vehicles, t_now=0.0, edge_lane_speeds=edge_lane_speeds)

    print()

    for vehicle_id, arrivals in schedule.items():
        displayed_arrivals = {visit_key: round(arrival_time, 2) for visit_key, arrival_time in arrivals.items()}
        print(f"vehicle {vehicle_id}: {displayed_arrivals}")

    print("\nArrivals by intersection")
    vehicles_by_id = {vehicle["id"]: vehicle for vehicle in vehicles}
    for intersection_id in road.intersections:
        arrivals_here = []

        for vehicle_id, arrivals in schedule.items():
            for visit_key, arrival_time in arrivals.items():
                physical_intersection = visit_key if isinstance(visit_key, str) else visit_key[0]
                if physical_intersection == intersection_id:
                    lane_id = vehicles_by_id[vehicle_id]["lanes"][visit_key]
                    arrivals_here.append((arrival_time, vehicle_id, lane_id, _vehicle_label(vehicle_id, visit_key)))

        print(f"\n{intersection_id}: ")

        for arrival_time, _vehicle_id, lane_id, label in sorted(arrivals_here):
            print(f"{label}, lane {lane_id}: {arrival_time:.2f} seconds")

    #print(f"arrivals for vehicle id 0: ", schedule[0])
