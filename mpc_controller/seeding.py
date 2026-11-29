"""Initial lap reference and seed speed selection."""




class SeedingMixin:
    """Initial lap reference and seed speed selection."""

    def seed_line_offset(self, lap_idx: int, s_val: float) -> float:
        if self.track.w_left is None or self.track.w_right is None:
            return 0.0

        wl, wr = self.track.widths_at(s_val, margin=self.seed_wall_margin)
        wl = max(0.0, wl)
        wr = max(0.0, wr)

        mode = lap_idx % 5

        if mode in (0, 1, 4):
            return 0.0
        if mode == 2:
            return self.seed_wall_alpha * wl
        if mode == 3:
            return -self.seed_wall_alpha * wr
        return 0.0


    def seed_lap_label(self, lap_idx: int) -> str:
        mode = lap_idx % 5
        if mode in (0, 1, 4): return "centerline"
        if mode == 2: return "left-biased"
        if mode == 3: return "right-biased"
        return "centerline"


    def current_seed_speed(self) -> float:
        label = self.seed_lap_label(self.current_lap_idx)
        if label in ("left-biased", "right-biased"):
            return self.seed_hug_speed
        return self.seed_speed
