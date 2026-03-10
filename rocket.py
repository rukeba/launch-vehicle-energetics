from typing import Optional, Sequence, Tuple
import numpy as np
from utils import Const


class BaseRocketStage:

    class StageState:
        def __init__(self) -> None:
            self.reset()

        def reset(self) -> None:
            self.used_propellant_mass = 0.0
            self.current_thrust_rate = 1.0


    def __init__(self,
            mass_dry: float,
            mass_propellant: float,
            impulse_spec_vacuum: float,
            thrust_sea_level: float,
            thrust_vacuum: float,
            height: float,
            diameter: float,
            impulse_spec_sea_level: float | None = None,
            ) -> None:
        self.mass_dry = mass_dry
        self.initial_propellant_mass = mass_propellant
        self.impulse_spec_sea_level = impulse_spec_sea_level
        self.impulse_spec_vacuum = impulse_spec_vacuum
        self.p_sea_level = thrust_sea_level
        self.p_vacuum = thrust_vacuum
        self.height = height
        self.diameter = diameter
        # effective nozzle area
        self.A_e = (self.p_vacuum - self.p_sea_level) / Const.P0
        # A_e =  12.08
        # state
        self.state = BaseRocketStage.StageState()


class BaseRocket:
    def __init__(self,
            name: str,
            stages: Sequence[Tuple[int,BaseRocketStage]],
            cx: Optional[float] = None,
            cx_profile: Optional[dict] = None,
            max_q: Optional[float] = None
            ) -> None:
        self.name = name
        self.stages = stages
        self.cx = cx
        self.cx_profile = cx_profile
        if cx_profile is not None:
            self.cx_profile_mach_numbers = np.array(list(cx_profile.keys()))
            self.cx_profile_values = np.array(list(cx_profile.values()))
        else:
            self.cx_profile_mach_numbers = np.array([])
            self.cx_profile_values = np.array([])
        self.max_q = max_q

    def get_stage(self, t:float) -> Tuple[int, BaseRocketStage, float]:
        for reverse_index, (stage_start_time, stage) in enumerate(self.stages[::-1]):
            if t >= stage_start_time:
                return len(self.stages)-1-reverse_index, stage, t-stage_start_time
        # first stage
        _, first_stage = self.stages[0]
        return 0, first_stage, t

    def initial_mass(self) -> Tuple[float, float]:
        m_dry, m_propellant = 0, 0
        for _, stage in self.stages:
            m_dry += stage.mass_dry
            m_propellant += stage.initial_propellant_mass
        return m_dry, m_propellant
