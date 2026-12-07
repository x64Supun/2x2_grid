import settings

# 3x3 layout. I1 is the northwest intersection.
# I1 -- I2 -- I5
# I4 -- I3 -- I6
# I7 -- I8 -- I9
intersection_positions = {
    "I1": (0, 0),
    "I2": (1, 0),
    "I3": (1, -1),
    "I4": (0, -1),
    "I5": (2, 0),
    "I6": (2, -1),
    "I7": (0, -2),
    "I8": (1, -2),
    "I9": (2, -2),
}
intersections = tuple(intersection_positions)

opposite_direction = {"N": "S", "E": "W", "S": "N", "W": "E"}
direction_offsets = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}

# Boundary nodes are the entry and exit points for the grid.
boundary_approaches = {
    "J0": ("I1", "W"),
    "J1": ("I1", "N"),
    "J2": ("I2", "N"),
    "J3": ("I5", "E"),
    "J4": ("I6", "E"),
    "J5": ("I8", "S"),
    "J6": ("I7", "S"),
    "J7": ("I4", "W"),
    "J8": ("I5", "N"),
    "J9": ("I9", "E"),
    "J10": ("I9", "S"),
    "J11": ("I7", "W"),
}
ring = tuple(boundary_approaches)

nodes = {
    node: (x * settings.spacing, y * settings.spacing)
    for node, (x, y) in intersection_positions.items()
}
for boundary, (intersection, side) in boundary_approaches.items():
    x, y = nodes[intersection]
    dx, dy = direction_offsets[side]
    nodes[boundary] = (x + dx * settings.stub, y + dy * settings.stub)

# Segment ID, endpoints, and travel direction from the first endpoint to the second.
# E3 through E6 extend from their original intersections to new grid intersections.
segments = (
    (0, "J0", "I1", "E"),
    (1, "J1", "I1", "S"),
    (2, "J2", "I2", "S"),
    (3, "I5", "I2", "W"),
    (4, "I6", "I3", "W"),
    (5, "I8", "I3", "N"),
    (6, "I7", "I4", "N"),
    (7, "J7", "I4", "E"),
    (8, "I1", "I2", "E"),
    (9, "I3", "I2", "N"),
    (10, "I4", "I3", "E"),
    (11, "I4", "I1", "N"),
    (12, "J3", "I5", "W"),
    (13, "J4", "I6", "W"),
    (14, "J5", "I8", "N"),
    (15, "J6", "I7", "N"),
    (16, "J8", "I5", "S"),
    (17, "J9", "I9", "W"),
    (18, "J10", "I9", "N"),
    (19, "J11", "I7", "E"),
    (20, "I5", "I6", "S"),
    (21, "I6", "I9", "S"),
    (22, "I7", "I8", "E"),
    (23, "I8", "I9", "E"),
)

edges = {}
entry_edge = {}
exit_edge = {}
incoming_edge = {intersection: {} for intersection in intersections}
outgoing_edge = {intersection: {} for intersection in intersections}
for segment_id, start, end, heading in segments:
    reverse_heading = opposite_direction[heading]
    forward_id = f"E{segment_id}{heading}"
    reverse_id = f"E{segment_id}{reverse_heading}"
    edges[forward_id] = (start, end)
    edges[reverse_id] = (end, start)

    if start in incoming_edge:
        incoming_edge[start][heading] = reverse_id
        outgoing_edge[start][heading] = forward_id
    else:
        entry_edge[start] = forward_id
        exit_edge[start] = reverse_id

    if end in incoming_edge:
        incoming_edge[end][reverse_heading] = forward_id
        outgoing_edge[end][reverse_heading] = reverse_id
    else:
        entry_edge[end] = reverse_id
        exit_edge[end] = forward_id

# Lane 0 is the rightmost lane in the direction of travel.
lane_ids = tuple(range(settings.number_of_lanes))
right_lane = lane_ids[0]
left_lane = lane_ids[-1]
edge_lanes = dict.fromkeys(edges, lane_ids)


# Movement ID -> departure side
destinations = {
    0: "E",    # WT
    1: "N",    # WL
    2: "W",    # NR
    3: "S",    # NT
    4: "E",    # NL
    5: "N",    # ER
    6: "W",    # ET
    7: "S",    # EL
    8: "E",    # SR
    9: "N",    # ST
    10: "W",   # SL
    11: "S",   # WR
}


# Movement ID -> arrival side
origins = {
    0: "W",    # WT
    1: "W",    # WL
    2: "N",    # NR
    3: "N",    # NT
    4: "N",    # NL
    5: "E",    # ER
    6: "E",    # ET
    7: "E",    # EL
    8: "S",    # SR
    9: "S",    # ST
    10: "S",   # SL
    11: "W",   # WR
}

# Movement ID -> turn type
turns = {
    0: "T",
    1: "L",
    2: "R",
    3: "T",
    4: "L",
    5: "R",
    6: "T",
    7: "L",
    8: "R",
    9: "T",
    10: "L",
    11: "R",
}

"""
both lanes may perform left, through, and right movements.
A vehicle preserves its lane number while crossing the intersection.
"""

through_movements = tuple(movement_id for movement_id in settings.directions if turns[movement_id] == "T")

through_lane_movements = tuple((movement_id, lane_id, lane_id) for movement_id in through_movements for lane_id in lane_ids)

lane_movements = tuple((movement_id, lane_id, lane_id) for movement_id in settings.directions for lane_id in lane_ids)



def lane_junction_distance(movement_id: int, lane_id: int) -> float:
    """
    return the complete distance traveled through an intersection.

    movement_id identifies the through, left, or right movement.
    lane_id identifies the trajectory used by that movement.
    """
    if movement_id not in turns:
        raise ValueError(f"Unknown movement: {movement_id}")

    if lane_id not in lane_ids:
        raise ValueError(f"Unknown lane: {lane_id}")

    turn = turns[movement_id]

    if turn == "T":
        return settings.junction_t
    elif turn == "L":
        return settings.junction_l_by_lane[lane_id]
    elif turn == "R":
        return settings.junction_r_by_lane[lane_id]

    raise ValueError(f"Unknown turn type: {turn}")


