"""A radio between robots: range, walls, limited bandwidth and lost packets."""

__version__ = "0.1.0"


class RadioError(Exception):
    """A problem the user can fix; shown without a traceback."""