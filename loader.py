from typing import List, Dict, Sequence

from config import Config
from rocket import BaseRocket, BaseRocketStage
from utils import get_class

class LaunchVehicleLoader:

    def __init__(self, config: Config) -> None:
        self._config = config

    def load(self) -> BaseRocket:
        if not self._config:
            raise Exception('Launch vehicle config name is not specified')
        stages = self._create_stages(self._config.get('stages'))
        kwargs = self._config.get('args', {})
        kwargs['stages'] = stages
        cls = get_class(self._config['class'])
        lv = cls(**kwargs)
        return lv

    def _create_stages(self, sc: Sequence[Dict]) -> List[BaseRocketStage]:
        stages = []
        for s in sc:
            cls = get_class(s['class'])
            kwargs = s['args']
            t = s['t']
            stage = cls(**kwargs)
            stages.append((t, stage))
        return stages
