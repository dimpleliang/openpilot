"""ars510: this branch's own on/off options, all kept in ONE param (ArsOptions, JSON) so that a new option needs no new
param key (param keys are compiled in: common/params_keys.h). Missing or unreadable -> everything off."""
import json

PARAM = "ArsOptions"


def read_options(params) -> dict:
  try:
    raw = params.get(PARAM)
    if raw is None:
      return {}
    if isinstance(raw, (bytes, str)):
      raw = json.loads(raw)
    return raw if isinstance(raw, dict) else {}
  except Exception:
    return {}


def get_option(params, name: str, default: bool = False) -> bool:
  return bool(read_options(params).get(name, default))


def set_option(params, name: str, value: bool):
  options = read_options(params)
  options[name] = bool(value)
  try:
    params.put(PARAM, options, block=True)
  except TypeError:
    params.put(PARAM, json.dumps(options))
