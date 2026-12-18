"""Isolated, simulation-only single-drone navigation research."""


def __getattr__(name):
    if name == 'NavigationEnv':
        from .env import NavigationEnv
        return NavigationEnv
    raise AttributeError(name)
