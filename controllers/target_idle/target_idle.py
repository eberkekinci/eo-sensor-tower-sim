'Keep the drone Robot alive while EO Supervisor owns its trajectory.'

from controller import Robot


class TargetIdle(Robot):
    def run(self) -> None:
        time_step = int(self.getBasicTimeStep())
        while self.step(time_step) != -1:
            pass


if __name__ == "__main__":
    TargetIdle().run()
