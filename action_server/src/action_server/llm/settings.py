"""
The planner's model settings now live in llm_client (LLM_PLANNING_DISCUSSION.md 5e, 36c). Kept here for the planner's
imports, with action_server's own ``.env/llm.env`` as the default file, so an existing local settings file keeps
working.
"""
from pathlib import Path

from llm_client import settings as _moved
from llm_client.settings import *  # noqa: F401,F403

globals().update({k: v for k, v in vars(_moved).items() if not k.startswith("__")})

# <repository>/action_server/src/action_server/llm/settings.py -> <repository>
DEFAULT_ENV_FILE = Path(__file__).resolve().parents[4] / ".env" / "llm.env"


def read_values(env_file=None, environ=None):
    """llm_client.settings.read_values with action_server's .env/llm.env as the default file"""
    return _moved.read_values(env_file or _default(environ), environ)


def load_settings(env_file=None, environ=None):
    """llm_client.settings.load_settings with action_server's .env/llm.env as the default file"""
    return _moved.load_settings(env_file or _default(environ), environ)


def _default(environ):
    """action_server's file, unless a variable names another one"""
    import os
    environ = os.environ if environ is None else environ
    if environ.get(_moved.ENV_FILE_VARIABLE) or environ.get(_moved.OLD_ENV_FILE_VARIABLE):
        return None
    return DEFAULT_ENV_FILE
