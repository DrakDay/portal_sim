"""Typed project configuration: config/*.yaml -> validated Config. The only YAML reader of the repository.

  loader.py      load_config(): base YAML + PORTAL_SIM_ENV overlay + PORTAL_SIM_* runtime variables + overrides
  schema/        one dataclass module per config/*.yaml (the place to add a key)
  model.py       Config: the typed sections, resource roots, as_dict() and file hashes
  conversion.py  raw mapping -> schema dataclasses; every error carries the dotted key path
  validation.py  rules that span several configuration files
  resources.py   ResourceRoots: runs / output / asset roots and what may be written where
  errors.py      ConfigError
"""
from portal_core.config.errors import ConfigError  # noqa: F401
from portal_core.config.loader import ROOT, load_config, load_experiment_yaml, read_json  # noqa: F401
from portal_core.config.model import Config  # noqa: F401
from portal_core.config.resources import ResourceRoots, display_path, relative_asset_path  # noqa: F401
