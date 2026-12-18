"""Pure-Python frontier detection and ranking for occupancy-grid exploration."""
from __future__ import annotations

from collections import deque
import math


FAILED_APPROACH_EXCLUSION_M = 0.35

_NEIGHBOURS = (
    (-1, -1), (0, -1), (1, -1),
    (-1, 0),           (1, 0),
    (-1, 1),  (0, 1),  (1, 1),
)


def footprint_inside_bounds(
    x: float,
    y: float,
    yaw: float,
    bounds: tuple[float, float, float, float],
    *,
    margin_m: float = 0.0,
    footprint: tuple[float, float, float] = (-1.741, 0.330, 0.715),
) -> bool:
    """Require all four footprint corners to stay inside arena inner walls.

    bounds are (xmin, xmax, ymin, ymax) in the Gazebo odometry/world frame.
    The robot footprint is asymmetric around its drive axle.
    """
    if len(bounds) != 4 or not all(math.isfinite(float(v)) for v in (*bounds, x, y, yaw, margin_m)):
        return False
    x_min, x_max, half_width = footprint
    bound_x_min, bound_x_max, bound_y_min, bound_y_max = map(float, bounds)
    bound_x_min += margin_m
    bound_x_max -= margin_m
    bound_y_min += margin_m
    bound_y_max -= margin_m
    if bound_x_min >= bound_x_max or bound_y_min >= bound_y_max:
        return False
    c, sn = math.cos(float(yaw)), math.sin(float(yaw))
    corners = [
        (float(x) + c * fx - sn * fy, float(y) + sn * fx + c * fy)
        for fx in (x_min, x_max)
        for fy in (-half_width, half_width)
    ]
    return all(
        bound_x_min <= cx <= bound_x_max and bound_y_min <= cy <= bound_y_max
        for cx, cy in corners
    )


def arena_coverage(
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    data,
    map_to_odom: tuple[float, float, float],
    bounds: tuple[float, float, float, float],
    *,
    origin_yaw: float = 0.0,
) -> dict:
    """Measure mapped cells inside a fixed odometry-frame arena rectangle.

    Cells outside the current SLAM grid count as unknown. This avoids inflating
    coverage by measuring only the smaller, currently published map rectangle.
    map_to_odom is (translation_x, translation_y, yaw).
    """
    width, height = int(width), int(height)
    resolution = float(resolution)
    if width < 1 or height < 1 or resolution <= 0 or len(data) != width * height:
        raise ValueError("Invalid occupancy-grid dimensions or resolution")
    if len(bounds) != 4 or len(map_to_odom) != 3:
        raise ValueError("bounds and map_to_odom must contain four and three values")
    values = tuple(float(v) for v in (*bounds, *map_to_odom, origin_x, origin_y, origin_yaw))
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Arena bounds and transforms must be finite")
    x_min, x_max, y_min, y_max = map(float, bounds)
    if x_min >= x_max or y_min >= y_max:
        raise ValueError("Arena bounds must have positive width and height")

    expected = max(1, math.ceil((x_max - x_min) / resolution)) * max(
        1, math.ceil((y_max - y_min) / resolution)
    )
    tx, ty, tf_yaw = map(float, map_to_odom)
    c_tf, s_tf = math.cos(tf_yaw), math.sin(tf_yaw)
    c_origin, s_origin = math.cos(float(origin_yaw)), math.sin(float(origin_yaw))
    c_min_x, c_occ = 0, 0
    free = occupied = unknown_map = uncertain = represented = 0

    for iy in range(height):
        for ix in range(width):
            local_x = (ix + 0.5) * resolution
            local_y = (iy + 0.5) * resolution
            map_x = float(origin_x) + c_origin * local_x - s_origin * local_y
            map_y = float(origin_y) + s_origin * local_x + c_origin * local_y
            world_x = tx + c_tf * map_x - s_tf * map_y
            world_y = ty + s_tf * map_x + c_tf * map_y
            if not (x_min <= world_x < x_max and y_min <= world_y < y_max):
                continue
            represented += 1
            value = int(data[iy * width + ix])
            if 0 <= value <= 20:
                free += 1
            elif value >= 65:
                occupied += 1
            elif value < 0:
                unknown_map += 1
            else:
                uncertain += 1

    missing = max(0, expected - represented)
    known = free + occupied
    unknown = unknown_map + uncertain + missing
    return {
        "coverage_pct": 100.0 * known / expected,
        "expected_cells": expected,
        "represented_cells": represented,
        "known_cells": known,
        "free_cells": free,
        "occupied_cells": occupied,
        "unknown_cells": unknown,
        "unknown_in_grid_cells": unknown_map,
        "uncertain_cells": uncertain,
        "missing_from_grid_cells": missing,
    }


def rank_frontiers(
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    data,
    robot_x: float,
    robot_y: float,
    visited=(),
    failed=(),
    *,
    min_clearance_m: float = 0.75,
    min_goal_distance_m: float = 1.0,
    max_goal_distance_m: float = 8.0,
    min_cluster_size: int = 4,
    max_results: int = 12,
    obstacle_data=None,
    obstacle_threshold: int = 80,
) -> list[dict]:
    """Return reachable-looking free-space frontier targets, ranked by gain/cost.

    A frontier is a known-free cell adjacent to at least one unknown cell.
    Distances to mapped obstacles are estimated with a conservative 8-neighbour
    grid distance. Nav2 remains responsible for the final footprint/collision
    check and path feasibility.
    """
    width, height = int(width), int(height)
    resolution = float(resolution)
    if width < 3 or height < 3 or resolution <= 0 or len(data) != width * height:
        return []

    count = width * height
    values = data
    use_costmap = obstacle_data is not None and len(obstacle_data) == count
    free = bytearray(count)
    unknown = bytearray(count)
    obstacle = bytearray(count)
    for index, raw in enumerate(values):
        value = int(raw)
        free[index] = 1 if 0 <= value <= 25 else 0
        unknown[index] = 1 if value < 0 else 0
        extra_cost = int(obstacle_data[index]) if use_costmap else -1
        obstacle[index] = 1 if value >= 65 or extra_cost >= obstacle_threshold else 0

    # Out-of-grid neighbours also represent unknown space, so a grid that is
    # entirely known-free can still expose valid map-edge frontiers.
    if not any(free):
        return []

    # Multi-source BFS provides a cheap, conservative clearance transform.
    distance = [height + width + 1] * count
    queue = deque()
    for index, is_obstacle in enumerate(obstacle):
        if is_obstacle:
            distance[index] = 0
            queue.append(index)
    if queue:
        while queue:
            index = queue.popleft()
            next_distance = distance[index] + 1
            y, x = divmod(index, width)
            for dx, dy in _NEIGHBOURS:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= width or ny >= height:
                    continue
                neighbour = ny * width + nx
                if next_distance < distance[neighbour]:
                    distance[neighbour] = next_distance
                    queue.append(neighbour)

    min_clearance_cells = int(math.ceil(min_clearance_m / resolution))
    min_distance_sq = min_goal_distance_m * min_goal_distance_m
    max_distance_sq = max_goal_distance_m * max_goal_distance_m
    visited = tuple((float(x), float(y)) for x, y in visited)
    failed = tuple((float(x), float(y)) for x, y in failed)

    frontier = bytearray(count)
    for y in range(height):
        row = y * width
        for x in range(width):
            index = row + x
            if not free[index] or distance[index] < min_clearance_cells:
                continue
            if use_costmap and int(obstacle_data[index]) >= obstacle_threshold:
                continue
            touches_unknown = False
            for dx, dy in _NEIGHBOURS:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= width or ny >= height:
                    # Cells beyond the current SLAM grid are unexplored. The
                    # explorer's arena-footprint and Nav2 path checks decide
                    # whether an edge frontier is actually safe to approach.
                    touches_unknown = True
                    break
                if unknown[ny * width + nx]:
                    touches_unknown = True
                    break
            if touches_unknown:
                frontier[index] = 1

    remaining = {i for i, value in enumerate(frontier) if value}
    results: list[dict] = []
    while remaining:
        seed = remaining.pop()
        component = [seed]
        q = deque([seed])
        while q:
            index = q.popleft()
            y, x = divmod(index, width)
            for dx, dy in _NEIGHBOURS:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= width or ny >= height:
                    continue
                neighbour = ny * width + nx
                if neighbour in remaining:
                    remaining.remove(neighbour)
                    component.append(neighbour)
                    q.append(neighbour)
        if len(component) < min_cluster_size:
            continue

        sum_x = sum_y = 0.0
        unknown_dx = unknown_dy = 0.0
        unknown_edges = 0
        for index in component:
            y, x = divmod(index, width)
            sum_x += x
            sum_y += y
            for dx, dy in _NEIGHBOURS:
                nx, ny = x + dx, y + dy
                if nx < 0 or ny < 0 or nx >= width or ny >= height:
                    unknown_dx += dx
                    unknown_dy += dy
                    unknown_edges += 1
                    continue
                if unknown[ny * width + nx]:
                    unknown_dx += dx
                    unknown_dy += dy
                    unknown_edges += 1

        centre_x = sum_x / len(component)
        centre_y = sum_y / len(component)
        ranked_options = []
        for index in component:
            y, x = divmod(index, width)
            wx = origin_x + (x + 0.5) * resolution
            wy = origin_y + (y + 0.5) * resolution
            dx_robot = wx - robot_x
            dy_robot = wy - robot_y
            distance_sq = dx_robot * dx_robot + dy_robot * dy_robot
            if distance_sq < min_distance_sq or distance_sq > max_distance_sq:
                continue
            if any((wx - vx) ** 2 + (wy - vy) ** 2 < 0.80 ** 2 for vx, vy in visited):
                continue
            if any(
                (wx - fx) ** 2 + (wy - fy) ** 2 < FAILED_APPROACH_EXCLUSION_M ** 2
                for fx, fy in failed
            ):
                continue
            clearance = distance[index] * resolution
            centroid_distance = math.hypot(x - centre_x, y - centre_y) * resolution
            robot_distance = math.sqrt(distance_sq)
            quality = clearance - 0.30 * centroid_distance - 0.08 * robot_distance
            ranked_options.append((quality, wx, wy, clearance, robot_distance))

        if not ranked_options:
            continue

        # A single frontier cluster can have several entry points. Returning
        # only its mathematical best cell made one blocked approach discard
        # an entire region. Offer up to four well-separated points along the
        # same frontier; Nav2 independently validates each full-footprint path.
        ranked_options.sort(reverse=True)
        chosen = []
        target_yaw = (
            math.atan2(unknown_dy, unknown_dx)
            if math.hypot(unknown_dx, unknown_dy) > 1e-6
            else None
        )
        for quality, target_x, target_y, clearance, robot_distance in ranked_options:
            if any(
                (target_x - old_x) ** 2 + (target_y - old_y) ** 2 < 0.50 ** 2
                for old_x, old_y in chosen
            ):
                continue
            yaw = target_yaw if target_yaw is not None else math.atan2(
                target_y - robot_y, target_x - robot_x
            )
            # Frontier length approximates information gain; quality selects
            # a different approach point, and distance penalizes long detours.
            gain = min(len(component), 2500) + 0.25 * min(unknown_edges, 5000)
            score = gain / ((robot_distance + 1.5) ** 0.85)
            results.append({
                "x": target_x,
                "y": target_y,
                "yaw": yaw,
                "score": score,
                "frontier_cells": len(component),
                "unknown_edges": unknown_edges,
                "clearance_m": clearance,
                "distance_m": robot_distance,
                "approach_quality": quality,
            })
            chosen.append((target_x, target_y))
            if len(chosen) >= 4:
                break

    results.sort(key=lambda item: item["score"], reverse=True)
    return results[:max_results]


def footprint_path_is_clear_hybrid(
    path_map,
    global_width,
    global_height,
    global_resolution,
    global_origin_x,
    global_origin_y,
    global_data,
    local_width=None,
    local_height=None,
    local_resolution=None,
    local_origin_x=None,
    local_origin_y=None,
    local_data=None,
    *,
    map_to_local=None,
    current_map_pose=None,
    local_check_radius_m=2.5,
    lethal_threshold=100,
    footprint=(-1.711, 0.300, 0.685),
):
    """Use live rolling LiDAR costmap near the robot, global SLAM farther away.

    The independent hard-overlap test uses the physical chassis footprint.
    Nav2 itself continues to use the separately padded footprint and inflation
    layers for planner/controller clearance.
    """
    global_args = (
        global_width, global_height, global_resolution,
        global_origin_x, global_origin_y, global_data,
    )
    if len(global_data) != int(global_width) * int(global_height):
        return False, 100
    use_local = (
        local_data is not None
        and local_width is not None and local_height is not None
        and local_resolution is not None and local_resolution > 0
        and local_origin_x is not None and local_origin_y is not None
        and len(local_data) == int(local_width) * int(local_height)
        and map_to_local is not None and current_map_pose is not None
        and local_check_radius_m > 0
    )
    if not use_local:
        return footprint_path_is_clear(
            path_map, *global_args, lethal_threshold=lethal_threshold,
            footprint=footprint,
        )

    tx, ty, tf_yaw = map(float, map_to_local)
    cx0, cy0 = map(float, current_map_pose)
    if not all(math.isfinite(v) for v in (tx, ty, tf_yaw, cx0, cy0)):
        return footprint_path_is_clear(
            path_map, *global_args, lethal_threshold=lethal_threshold,
            footprint=footprint,
        )

    c_tf, s_tf = math.cos(tf_yaw), math.sin(tf_yaw)
    local_x_max = float(local_origin_x) + int(local_width) * float(local_resolution)
    local_y_max = float(local_origin_y) + int(local_height) * float(local_resolution)
    local_poses, global_poses = [], []
    fx_min, fx_max, half_width = footprint

    for map_x, map_y, map_yaw in path_map:
        map_x, map_y, map_yaw = float(map_x), float(map_y), float(map_yaw)
        if math.hypot(map_x-cx0, map_y-cy0) > local_check_radius_m:
            global_poses.append((map_x, map_y, map_yaw))
            continue
        local_x = tx + c_tf*map_x - s_tf*map_y
        local_y = ty + s_tf*map_x + c_tf*map_y
        local_yaw = map_yaw + tf_yaw
        c_pose, s_pose = math.cos(local_yaw), math.sin(local_yaw)
        corners = [
            (local_x+c_pose*fx-s_pose*fy, local_y+s_pose*fx+c_pose*fy)
            for fx in (fx_min, fx_max)
            for fy in (-half_width, half_width)
        ]
        covered = (
            min(p[0] for p in corners) >= float(local_origin_x)
            and max(p[0] for p in corners) < local_x_max
            and min(p[1] for p in corners) >= float(local_origin_y)
            and max(p[1] for p in corners) < local_y_max
        )
        if covered:
            local_poses.append((local_x, local_y, local_yaw))
        else:
            global_poses.append((map_x, map_y, map_yaw))

    max_seen = 0
    if local_poses:
        clear, cost = footprint_path_is_clear(
            local_poses, local_width, local_height, local_resolution,
            local_origin_x, local_origin_y, local_data,
            lethal_threshold=lethal_threshold, footprint=footprint,
        )
        max_seen = max(max_seen, cost)
        if not clear:
            return False, max_seen
    if global_poses:
        clear, cost = footprint_path_is_clear(
            global_poses, *global_args, lethal_threshold=lethal_threshold,
            footprint=footprint,
        )
        max_seen = max(max_seen, cost)
        if not clear:
            return False, max_seen
    return True, max_seen


def footprint_path_is_clear(
    path,
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    costmap_data,
    *,
    lethal_threshold: int = 100,
    footprint: tuple[float, float, float] = (-1.711, 0.300, 0.685),
    unknown_is_blocked: bool = False,
) -> tuple[bool, int]:
    """Check the physical asymmetric chassis footprint along a Nav2 path.

    The costmaps retain a 0.03 m padded footprint and inflation gradient for
    Nav2 planning/controller safety. This independent hard-obstacle-overlap
    check should not count a hard cell that lies only in the padding margin.
    """
    width, height = int(width), int(height)
    if resolution <= 0 or len(costmap_data) != width * height:
        return False, 100
    x_min, x_max, half_width = footprint
    max_seen = 0
    for pose_x, pose_y, yaw in path:
        c, sn = math.cos(float(yaw)), math.sin(float(yaw))
        corners = [
            (pose_x + c * x - sn * y, pose_y + sn * x + c * y)
            for x in (x_min, x_max)
            for y in (-half_width, half_width)
        ]
        min_ix = int((min(p[0] for p in corners) - origin_x) / resolution)
        max_ix = int((max(p[0] for p in corners) - origin_x) / resolution)
        min_iy = int((min(p[1] for p in corners) - origin_y) / resolution)
        max_iy = int((max(p[1] for p in corners) - origin_y) / resolution)
        if min_ix < 0 or min_iy < 0 or max_ix >= width or max_iy >= height:
            return False, 100
        for iy in range(min_iy, max_iy + 1):
            cy = origin_y + (iy + 0.5) * resolution
            for ix in range(min_ix, max_ix + 1):
                cx = origin_x + (ix + 0.5) * resolution
                dx, dy = cx - pose_x, cy - pose_y
                rx = c * dx + sn * dy
                ry = -sn * dx + c * dy
                if x_min <= rx <= x_max and abs(ry) <= half_width:
                    value = int(costmap_data[iy * width + ix])
                    max_seen = max(max_seen, value)
                    if value < 0 and unknown_is_blocked:
                        return False, value
                    if value >= lethal_threshold:
                        return False, max_seen
    return True, max_seen
