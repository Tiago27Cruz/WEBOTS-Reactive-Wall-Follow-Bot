class PD:
    """
    PD controller class to compute linear and angular velocities.
    """
    def __init__(self, previous_time: float, Kp: float, Kd: float, Ki: float) -> None:
        self.Kp=Kp
        self.Kd=Kd
        self.Ki=Ki
        self.previous_error = 0.0
        self.previous_time = previous_time

    def computeP(self, error: float) -> float:
        P = self.Kp * error
        return P

    def computeD(self, error: float, dt: float) -> float:
        error_derivative = (error - self.previous_error) / dt if dt > 0 else 0.0
        self.previous_error = error
        D = self.Kd * error_derivative
        return D

    def computeDt(self, current_time: float) -> float:
        dt = (current_time - self.previous_time) / 1e9 if self.previous_time is not None else 0.0
        self.previous_time = current_time
        return dt

    def computePD(self, error: float, current_time: float) -> tuple[float, float]:
        dt = self.computeDt(current_time)
        P = self.computeP(error)
        D = self.computeD(error, dt)
        return P, D
