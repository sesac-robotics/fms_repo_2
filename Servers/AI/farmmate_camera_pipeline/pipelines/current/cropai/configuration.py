"""Resolve only declared path fields, relative to the config file, not the shell cwd."""
import copy
import os
from pathlib import Path
import re
import yaml


def load_config(path):
    path=Path(path).expanduser().resolve()
    config=yaml.safe_load(path.read_text())
    if not isinstance(config,dict):raise ValueError('config must be a mapping')
    config=copy.deepcopy(config)
    components=[config.get('detector',{}),config.get('tracker',{}),config.get('inspection',{})]
    components.extend(config.get('inspections',[]))
    components.extend(config.get('models',[]))
    for component in components:
        for key in ('weights','resnet','v2b','type_model','config'):
            value=component.get(key)
            if value is None:continue
            if not isinstance(value,str):raise ValueError(f'{key} must be a path string')
            expanded=os.path.expandvars(os.path.expanduser(value))
            if re.search(r'\$\{?\w+',expanded):raise ValueError(f'Unset environment variable in {key}: {value}')
            target=Path(expanded)
            component[key]=str((path.parent/target).resolve() if not target.is_absolute() else target)
    return config
