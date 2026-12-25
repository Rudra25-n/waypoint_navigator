def generate_sweep(x_min, x_max, y_min, y_max, spacing):
    """Lawnmower (boustrophedon) sweep: rows along x, stepping in y,
    alternating direction each row so the robot never doubles back."""
    if spacing <= 0:
        raise ValueError('spacing must be > 0')

    def steps(lo, hi):
        n = int(round((hi - lo) / spacing))
        return [round(lo + i * spacing, 3) for i in range(n + 1)]

    xs, ys = steps(x_min, x_max), steps(y_min, y_max)
    points = []
    for row, y in enumerate(ys):
        row_xs = xs if row % 2 == 0 else list(reversed(xs))
        points.extend((x, y) for x in row_xs)
    return points
