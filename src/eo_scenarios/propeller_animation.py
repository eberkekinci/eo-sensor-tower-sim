'EO graphics-only blade phases; motors and airframe dynamics stay idle.'
from dataclasses import dataclass
import json
import math
from pathlib import Path

# Stock Mavic shaft +Z, with alternating handedness; no new devices or frames.
# (exposed graphics rotation, internal graphics DEF, original Propeller DEF, sign)
ROTORS = (
    ('rearLeftBladeRotation', 'REAR_LEFT_BLADE_GRAPHICS', 'REAR_LEFT_HP_HELIX', -1),
    ('rearRightBladeRotation', 'REAR_RIGHT_BLADE_GRAPHICS', 'REAR_RIGHT_HP_HELIX', 1),
    ('frontRightBladeRotation', 'FRONT_RIGHT_BLADE_GRAPHICS', 'FRONT_RIGHT_HP_HELIX', -1),
    ('frontLeftBladeRotation', 'FRONT_LEFT_BLADE_GRAPHICS', 'FRONT_LEFT_HP_HELIX', 1),
)


@dataclass(frozen=True)
class PropellerAnimationConfig:
    enabled: bool
    visual_speed_rad_s: float

    def rotation(self, sim_time_s: float, direction: int) -> list[float]:
        phase = (self.visual_speed_rad_s * sim_time_s) % math.tau if self.enabled else 0.
        return [0., 0., 1., direction * phase]


def load_propeller_animation(root: Path) -> PropellerAnimationConfig:
    path = root / 'config/propeller_animation.json'
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or set(data) != {'enabled', 'visual_speed_rad_s'}:
        raise ValueError(f'{path}: expected enabled and visual_speed_rad_s')
    if type(data['enabled']) is not bool:
        raise ValueError(f'{path}: enabled must be boolean')
    speed = data['visual_speed_rad_s']
    if type(speed) not in (int, float) or not math.isfinite(speed) or speed <= 0:
        raise ValueError(f'{path}: visual_speed_rad_s must be finite and positive')
    return PropellerAnimationConfig(**data)


class PropellerAnimation:
    def __init__(self, config: PropellerAnimationConfig, aircraft) -> None:
        self.config = config
        self.fields = []
        for name, node in aircraft:
            for field_name, _, _, direction in ROTORS:
                field = node.getField(field_name)
                if field is None:
                    raise RuntimeError(f'{name}: missing {field_name}; use AnimatedMavic.proto')
                self.fields.append((field, direction))

    def apply(self, sim_time_s: float) -> None:
        # Four rotations computed once, then shared across the fleet. No I/O.
        rotations = {sign: self.config.rotation(sim_time_s, sign) for sign in (-1, 1)}
        for field, direction in self.fields:
            field.setSFRotation(rotations[direction])
