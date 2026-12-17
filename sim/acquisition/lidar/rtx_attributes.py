"""Translate portable LiDAR settings into Isaac RTX attributes."""


def rtx_range_attributes(sim_min_range_m: float) -> dict[str, float]:
    return {
        'omni:sensor:Core:nearRangeM': sim_min_range_m,
        'omni:sensor:Core:minDistBetweenEchosM': sim_min_range_m,
    }
