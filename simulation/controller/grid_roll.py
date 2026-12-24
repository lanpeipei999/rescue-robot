def rolls(t, i):
    for n in [18, 20, 16, 22, 14]:
        for w in [0, -2, -4, 2, -6, -8, -10, -12]:
            if i == 2:
                w -= 8
            pre = [(n, 40, w, 0), (36, 0, 0, 1)]
            z = t.clone().run(pre)
            for v, r in [
                (-7, -3),
                (-7, -2),
                (-7, 0),
                (-7, 1),
                (-7, -1),
                (-5, -2),
                (-5, 0),
                (-9, 0),
                (-9, -2),
                (-5, 1),
            ]:
                b = z.clone()
                for k in range(1, 14):
                    b.run([(10, v, r, 1)])
                    if b.peak >= 0.998 or b.d.qpos[11] < 0.06:
                        break
                    delta = t.offset(3)[0] - b.offset(3)[0]
                    if delta > 8:
                        for j in range(0, 16, 4):
                            post = [(j, v, r, 1), (18, -45, 0, 1), (36, 0, 0, 0)]
                            h = b.clone().run(post)
                            if h.peak < 0.998 and t.offset(3)[0] - h.offset(3)[0] > 37:
                                print(
                                    "FOUND",
                                    i,
                                    n,
                                    w,
                                    k * 10 + j,
                                    v,
                                    r,
                                    h.pose(),
                                    h.offset(3),
                                    h.peak,
                                    flush=True,
                                )
                                yield h, pre + [(k * 10 + j, v, r, 1)] + post[1:]
                                break
                        break
