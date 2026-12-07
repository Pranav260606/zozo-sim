"""Emo-style eyes: changes the size of the two cyan eye shapes. Purely visual."""
EYES = {   # (left, right) half sizes (x, y, z)
    "idle": ((0.0015, 0.010, 0.015), (0.0015, 0.010, 0.015)),
    "blink": ((0.0015, 0.010, 0.003), (0.0015, 0.010, 0.003)),
    "listening": ((0.0015, 0.012, 0.021), (0.0015, 0.012, 0.021)),
    "happy": ((0.0015, 0.014, 0.006), (0.0015, 0.014, 0.006)),
    "confused": ((0.0015, 0.010, 0.020), (0.0015, 0.010, 0.008)),
}


class Face:
    def __init__(self, model):
        self.m = model
        self.ids = [model.geom("eye_l").id, model.geom("eye_r").id]
        self.current = None

    def show(self, name):
        if name != self.current:
            for gid, size in zip(self.ids, EYES[name]):
                self.m.geom_size[gid] = size
            self.current = name
