import os.path
from typing import Any, Dict, Sequence
import yaml

class Config:
    CONFIG_DIR = "config"

    def __init__(self, name: str) -> None:
        self._config_path = os.path.join( self.CONFIG_DIR, f'{name}.yaml')
        if os.path.exists(self._config_path):
            f = open(self._config_path, 'rb')
            self.raw: Dict = yaml.load(f, Loader=yaml.FullLoader)
            f.close()
        else:
            raise RuntimeError(f'Config file {self._config_path} not found')

    def __getitem__(self, key: str) -> Dict | Sequence[Dict]:
        return self.raw[key]

    def get(self, key: str, default=None) -> Any:
        return self.raw.get(key, default)
