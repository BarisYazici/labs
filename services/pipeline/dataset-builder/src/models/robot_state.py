from pydantic import BaseModel


class RobotState(BaseModel):
    """Represents the state information for a robotics system.

    Attributes:
        timestamp_ns (int): Capture time in epoch nanoseconds (sensor ``header.stamp`` when
            available, otherwise the bag arrival ``log_time``).
        publish_time_ns (int): Time in epoch nanoseconds when the data was published.
        log_time_ns (int): Bag arrival time in epoch nanoseconds (``message.log_time``).
        values (list[float]): Values of the state information.
        names (list[str]): Names associated with the values.

    """

    timestamp_ns: int
    publish_time_ns: int
    log_time_ns: int
    values: list[float]
    names: list[str]
