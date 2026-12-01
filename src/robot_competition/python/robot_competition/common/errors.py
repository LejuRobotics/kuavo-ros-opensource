class RoundStartupError(RuntimeError):
    """A recognized control failure before recording/task startup."""


class BagAuditError(RuntimeError):
    """A closed BAG violates a known data-quality requirement."""
    def __init__(self, message, details=None):
        super().__init__(message)
        self.details = details or {}


class BagRecordingError(RuntimeError):
    """A recording failed to close; retry only after checking storage."""
    def __init__(self, message, directory, seed):
        super().__init__(message)
        self.directory = directory
        self.seed = seed


class ScoreWriteError(RuntimeError):
    """An eval score file could not be persisted; never retry the round."""
