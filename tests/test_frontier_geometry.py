"""Safety and frontier-selection tests for live occupancy-grid exploration."""
from deployment.physical_ai.scripts.frontier_geometry import (
    footprint_path_is_clear, rank_frontiers, footprint_inside_bounds,
    footprint_path_is_clear_hybrid, arena_coverage,
)


def test_rank_frontiers_finds_known_free_boundary_to_unknown():
    width = height = 30
    data = [-1] * (width * height)
    for y in range(8, 22):
        for x in range(8, 22):
            data[y * width + x] = 0

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 1.5, 1.5,
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=3, max_results=10,
    )

    assert candidates
    assert all(0.8 <= c["x"] <= 2.2 and 0.8 <= c["y"] <= 2.2 for c in candidates)
    assert all(c["frontier_cells"] >= 3 for c in candidates)


def test_frontier_selection_respects_lethal_obstacle_buffer():
    width = height = 30
    data = [-1] * (width * height)
    for y in range(5, 25):
        for x in range(5, 25):
            data[y * width + x] = 0
    costmap = [0] * (width * height)
    # A lethal column near the east edge should keep targets away from it.
    for y in range(4, 26):
        costmap[y * width + 22] = 100

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 1.2, 1.5,
        min_clearance_m=0.30, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=2, max_results=20,
        obstacle_data=costmap, obstacle_threshold=95,
    )

    assert candidates
    assert all(c["clearance_m"] >= 0.30 for c in candidates)
    assert all(c["x"] < 2.2 for c in candidates)


def test_footprint_path_check_rejects_lethal_cell_under_asymmetric_robot():
    width = height = 60
    resolution = 0.10
    origin_x = origin_y = 0.0
    data = [0] * (width * height)
    # Robot drive axle at (2.5, 2.5): this cell is within its forward footprint.
    ix, iy = int(2.2 / resolution), int(2.5 / resolution)
    data[iy * width + ix] = 100

    clear, max_cost = footprint_path_is_clear(
        [(2.5, 2.5, 0.0)], width, height, resolution,
        origin_x, origin_y, data, lethal_threshold=99,
    )

    assert not clear
    assert max_cost == 100


def test_footprint_path_check_allows_lethal_cell_outside_robot_envelope():
    width = height = 60
    resolution = 0.10
    data = [0] * (width * height)
    # Cell is >0.33 m ahead of the drive axle, outside the configured footprint.
    ix, iy = int(3.0 / resolution), int(2.5 / resolution)
    data[iy * width + ix] = 100

    clear, max_cost = footprint_path_is_clear(
        [(2.5, 2.5, 0.0)], width, height, resolution,
        0.0, 0.0, data, lethal_threshold=99,
    )

    assert clear
    assert max_cost == 0


def test_arena_boundary_filter_rejects_frontier_beyond_south_wall():
    bounds = (-2.90, 10.90, -5.90, 5.90)
    # Heading south: the robot's forward corner extends beyond the south wall.
    assert not footprint_inside_bounds(1.0, -5.75, -1.5708, bounds, margin_m=0.08)


def test_arena_boundary_filter_accepts_frontier_with_full_footprint_inside():
    bounds = (-2.90, 10.90, -5.90, 5.90)
    assert footprint_inside_bounds(4.0, 1.0, 0.4, bounds, margin_m=0.08)


def test_frontier_cluster_offers_multiple_separated_approach_points():
    width = height = 40
    data = [-1] * (width * height)
    for y in range(8, 25):
        for x in range(8, 30):
            data[y * width + x] = 0

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 1.7, 1.7,
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=3, max_results=30,
    )

    assert len(candidates) >= 2
    assert all(c["frontier_cells"] == candidates[0]["frontier_cells"] for c in candidates[:4])
    for i, first in enumerate(candidates[:4]):
        for second in candidates[i + 1:4]:
            separation = ((first["x"]-second["x"])**2 + (first["y"]-second["y"])**2)**0.5
            assert separation >= 0.50 - 1e-9



def _hybrid_test_grid():
    width = height = 80
    resolution = 0.10
    origin_x = origin_y = -4.0
    data = [0] * (width * height)
    return width, height, resolution, origin_x, origin_y, data


def test_hybrid_validator_uses_live_local_map_for_near_stale_global_footprint():
    width, height, resolution, ox, oy, global_data = _hybrid_test_grid()
    local_data = [0] * (width * height)
    # Simulate a stale occupied mark beneath the robot in the global map.
    ix, iy = int((2.5-ox)/resolution), int((2.5-oy)/resolution)
    global_data[iy*width+ix] = 100

    ok, cost = footprint_path_is_clear_hybrid(
        [(2.5,2.5,0.0), (2.8,2.5,0.0)],
        width,height,resolution,ox,oy,global_data,
        width,height,resolution,ox,oy,local_data,
        map_to_local=(0.0,0.0,0.0), current_map_pose=(2.5,2.5),
        local_check_radius_m=2.5, lethal_threshold=100,
    )

    assert ok
    assert cost == 0


def test_hybrid_validator_still_rejects_hard_obstacle_in_live_local_costmap():
    width, height, resolution, ox, oy, global_data = _hybrid_test_grid()
    local_data = [0] * (width * height)
    ix, iy = int((2.3-ox)/resolution), int((2.5-oy)/resolution)
    local_data[iy*width+ix] = 100

    ok, cost = footprint_path_is_clear_hybrid(
        [(2.5,2.5,0.0)],
        width,height,resolution,ox,oy,global_data,
        width,height,resolution,ox,oy,local_data,
        map_to_local=(0.0,0.0,0.0), current_map_pose=(2.5,2.5),
        local_check_radius_m=2.5, lethal_threshold=100,
    )

    assert not ok
    assert cost == 100


def test_hybrid_validator_uses_global_map_for_far_path_points():
    width, height, resolution, ox, oy, global_data = _hybrid_test_grid()
    local_data = [0] * (width * height)
    ix, iy = int((3.5-ox)/resolution), int((2.5-oy)/resolution)
    global_data[iy*width+ix] = 100

    ok, cost = footprint_path_is_clear_hybrid(
        [(3.5,2.5,0.0)],
        width,height,resolution,ox,oy,global_data,
        width,height,resolution,ox,oy,local_data,
        map_to_local=(0.0,0.0,0.0), current_map_pose=(2.5,2.5),
        local_check_radius_m=0.5, lethal_threshold=100,
    )

    assert not ok
    assert cost == 100


def test_hybrid_validator_does_not_treat_padding_only_cell_as_body_overlap():
    width, height, resolution, ox, oy, global_data = _hybrid_test_grid()
    local_data = [0] * (width * height)
    # Cell is in the 3 cm padding strip behind the physical chassis, not under it.
    ix, iy = int((0.77-ox)/resolution), int((2.83-oy)/resolution)
    local_data[iy*width+ix] = 100

    ok, cost = footprint_path_is_clear_hybrid(
        [(2.5,2.5,0.0)],
        width,height,resolution,ox,oy,global_data,
        width,height,resolution,ox,oy,local_data,
        map_to_local=(0.0,0.0,0.0), current_map_pose=(2.5,2.5),
        local_check_radius_m=2.5, lethal_threshold=100,
    )

    assert ok
    assert cost == 0


def test_arena_coverage_counts_grid_area_missing_from_current_map_as_unknown():
    # The room is 20 x 10 cells, but SLAM has mapped only its left half.
    width, height = 10, 10
    data = [0] * (width * height)
    metrics = arena_coverage(
        width, height, 1.0, 0.0, 0.0, data,
        (0.0, 0.0, 0.0), (0.0, 20.0, 0.0, 10.0),
    )

    assert metrics["expected_cells"] == 200
    assert metrics["represented_cells"] == 100
    assert metrics["known_cells"] == 100
    assert metrics["missing_from_grid_cells"] == 100
    assert metrics["unknown_cells"] == 100
    assert metrics["coverage_pct"] == 50.0


def test_arena_coverage_transforms_rotated_map_cells_into_odom_bounds():
    data = [0] * 100
    metrics = arena_coverage(
        10, 10, 1.0, 0.0, 0.0, data,
        (0.0, 0.0, 1.5707963267948966), (-10.0, 0.0, 0.0, 10.0),
    )

    assert metrics["represented_cells"] == 100
    assert metrics["known_cells"] == 100
    assert metrics["coverage_pct"] == 100.0


def test_arena_coverage_counts_unknown_and_uncertain_cells_as_unmapped():
    data = [0] * 100
    data[0] = -1
    data[1] = 45
    metrics = arena_coverage(
        10, 10, 1.0, 0.0, 0.0, data,
        (0.0, 0.0, 0.0), (0.0, 10.0, 0.0, 10.0),
    )

    assert metrics["known_cells"] == 98
    assert metrics["unknown_cells"] == 2
    assert metrics["coverage_pct"] == 98.0


def test_failed_frontier_approach_does_not_blacklist_nearby_cluster_entries():
    width = height = 40
    data = [-1] * (width * height)
    for y in range(8, 25):
        for x in range(8, 30):
            data[y * width + x] = 0

    args = (
        width, height, 0.10, 0.0, 0.0, data, 1.7, 1.7,
    )
    options = dict(
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=3, max_results=30,
    )
    first = rank_frontiers(*args, **options)
    assert len(first) >= 2

    failed_point = (first[0]["x"], first[0]["y"])
    retries = rank_frontiers(*args, failed=[failed_point], **options)

    assert retries
    distances = [
        ((item["x"]-failed_point[0])**2 + (item["y"]-failed_point[1])**2)**0.5
        for item in retries
    ]
    assert all(distance >= 0.35 - 1e-9 for distance in distances)
    assert any(0.35 <= distance < 1.0 for distance in distances)


def test_rank_frontiers_detects_unmapped_space_beyond_grid_edge():
    width = height = 20
    # The entire published grid is known free; the space beyond its border is
    # still unexplored and must remain eligible for frontier discovery.
    data = [0] * (width * height)

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 1.0, 1.0,
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=2, max_results=20,
    )

    assert candidates
    assert all(
        min(
            abs(c["x"] - 0.05),
            abs(c["x"] - 1.95),
            abs(c["y"] - 0.05),
            abs(c["y"] - 1.95),
        ) < 1e-9
        for c in candidates
    )


def test_map_edge_frontier_heading_points_toward_unmapped_space():
    width = height = 20
    data = [100] * (width * height)
    # A free corridor reaches only the east edge; the only unknown region is
    # outside that edge, so frontier headings should point east.
    for y in range(8, 13):
        for x in range(12, 20):
            data[y * width + x] = 0

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 1.0, 1.0,
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=4.0, min_cluster_size=2, max_results=10,
    )

    assert candidates
    assert all(abs(c["x"] - 1.95) < 1e-9 for c in candidates)
    assert all(abs(c["yaw"]) < 1e-9 for c in candidates)


def test_frontier_components_do_not_wrap_across_grid_rows():
    width = height = 10
    data = [-1] * (width * height)
    # These cells are only adjacent if a flattened index is allowed to wrap
    # from the left edge of one row to the right edge of the previous row.
    data[5 * width + 0] = 0
    data[4 * width + 9] = 0

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 0.5, 0.5,
        min_clearance_m=0.0, min_goal_distance_m=0.1,
        max_goal_distance_m=5.0, min_cluster_size=2, max_results=10,
    )

    assert candidates == []


def test_edge_frontier_clearance_transform_propagates_to_grid_border():
    width = height = 12
    data = [-1] * (width * height)
    # Free edge cells are only 0.2 m from this obstacle column. With a 0.25 m
    # minimum clearance they must not become frontier goals.
    for y in range(3, 7):
        data[y * width + 9] = 100
        data[y * width + 10] = 0
        data[y * width + 11] = 0

    candidates = rank_frontiers(
        width, height, 0.10, 0.0, 0.0, data, 0.5, 0.5,
        min_clearance_m=0.25, min_goal_distance_m=0.1,
        max_goal_distance_m=5.0, min_cluster_size=2, max_results=10,
    )

    assert candidates == []


def test_safety_footprint_check_rejects_unknown_cells_when_fail_closed_enabled():
    width = height = 60
    resolution = 0.10
    data = [0] * (width * height)
    # One unknown cell is under the rear half of the asymmetric chassis.
    ix, iy = int(1.2 / resolution), int(2.5 / resolution)
    data[iy * width + ix] = -1

    clear, _ = footprint_path_is_clear(
        [(2.5, 2.5, 0.0)], width, height, resolution,
        0.0, 0.0, data, lethal_threshold=90, unknown_is_blocked=True,
    )

    assert not clear
