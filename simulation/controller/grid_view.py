import numpy as np, cv2, math


def masks(rgb):
    r, g, b = cv2.split(rgb.astype(np.int16))
    return (
        (r > g + 40) & (g > b + 26),
        (b > r + 28) & (g > r + 16) & (b > g + 5),
        (g > r + 40) & (g > b + 40),
    )


def outlines(mask):
    contours, _ = cv2.findContours(
        mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )
    return sorted(
        [c for c in contours if cv2.contourArea(c) > 2200],
        key=lambda c: cv2.boundingRect(c)[0],
    )


def locate(rgb):
    orange, blue, green = masks(rgb)
    edges = outlines(orange)
    if len(edges) != 2 or blue.sum() < 3000 or green.sum() < 3000:
        return
    # At the starting view both ends of the front orange row are visible.
    p = math.radians(12)
    cs, sn = math.cos(p), math.sin(p)
    X, Y, Z = np.array(
        [(x, y, z) for x in (-20, 20) for y in (41, 121) for z in (0.05, 40.05)]
    ).T

    def project(params):
        x, y, a = params
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        xx = X[:, None] + np.array([60.75, -60.75]) - x
        f = s * xx - c * (Y[:, None] - y) + 51 - 6.06 * cs - 53.97 * sn
        h = 102 - 6.06 * sn + 53.97 * cs - Z[:, None]
        d = f * cs + h * sn
        return np.stack(
            (
                320 - 560 * (c * xx + s * (Y[:, None] - y)) / d,
                240 + 560 * (h * cs - f * sn) / d,
            ),
            axis=-1,
        )

    def score(params):
        pix = project(params)
        loss = 0
        for k, edge in enumerate(edges):
            hull = cv2.convexHull(pix[:, k].astype(np.float32)).reshape(-1, 2)
            a, b = np.roll(hull, -1, axis=0).T - hull.T
            delta = edge[:, 0, None, :] + 0.5 - hull
            dist = (delta[:, :, 1] * a - delta[:, :, 0] * b) / np.hypot(a, b)
            loss += np.mean(
                np.sort((dist.min(axis=1) - 0.45) ** 2)[: int(0.74 * len(edge))]
            )
        return loss

    best = (60, 370.75, 0)
    for step in [8, 4, 2, 1]:
        options = []
        for yaw in range(-6, 7):
            xx, yy, _ = best
            xx -= round((yaw - best[2]) * 6)
            for x in range(xx - step * 2, xx + step * 2 + 1, step):
                for dy in range(-2 * step, 2 * step + 1, step):
                    opts = (x, yy + dy, yaw)
                    options.append((score(opts), opts))
        loss, best = min(options)
    # A small yaw change can look like a lateral shift. Refine both together
    # before committing to a contact path, including half-degree headings.
    x,y,a=best
    options=[(loss,best)]
    for da in [-0.5,0,0.5]:
        for dx in [-1,-0.5,0,0.5,1]:
            for dy in [-1,-0.5,0,0.5,1]:
                candidate=(x-6*da+dx,y+dy,a+da)
                options.append((score(candidate),candidate))
    refined, candidate = min(options, key=lambda item:item[0])
    # Keep the coarser estimate for differences below raster quantization noise.
    if refined < 0.6 * loss:
        loss, best = refined, candidate
    if loss < 0.4:
        return best, loss
