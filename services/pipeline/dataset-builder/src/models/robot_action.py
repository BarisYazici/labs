from pydantic import BaseModel


class RobotAction(BaseModel):
    """Represents a single robot action.

    Attributes:
        timestamp_ns (int): Capture time in epoch nanoseconds (sensor ``header.stamp`` when
            available, otherwise the bag arrival ``log_time``).
        publish_time_ns (int): The time the action was published, in epoch nanoseconds.
        log_time_ns (int): Bag arrival time in epoch nanoseconds (``message.log_time``).
        values (list[float]): The values associated with the robot action.
        names (list[str]): The names of the action dimensions.
    """

    timestamp_ns: int
    publish_time_ns: int
    log_time_ns: int
    values: list[float]
    names: list[str]
