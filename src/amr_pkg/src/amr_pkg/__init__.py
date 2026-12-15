from .navigation.amr import AMR, Param

default = 'default'

__all__ = ['AMR', 'amr', 'Param', 'default']


def __getattr__(name):
    if name == 'amr':
        from .navigation.amr import amr
        globals()['amr'] = amr
        return globals()[name]
    raise AttributeError(f'module {__name__!r} has no attribute {name!r}')
