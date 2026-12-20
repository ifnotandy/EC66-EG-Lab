from .cell_adapter import EC66

def make_adapter(config):
    return EC66(config, replay=True)
