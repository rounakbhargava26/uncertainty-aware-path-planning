def update_uncertainty(uncertainty_map, robot_pos, fog_region=None, fog_strength=0.4):
    rx, ry = robot_pos

    for x in range(uncertainty_map.shape[0]):
        for y in range(uncertainty_map.shape[1]):
            dist = abs(x - rx) + abs(y - ry)
            base = min(1.0, dist / 8.0)

            if fog_region:
                (x1, y1), (x2, y2) = fog_region
                if x1 <= x <= x2 and y1 <= y <= y2:
                    base = min(1.0, base + fog_strength)

            uncertainty_map[x, y] = base

    return uncertainty_map
