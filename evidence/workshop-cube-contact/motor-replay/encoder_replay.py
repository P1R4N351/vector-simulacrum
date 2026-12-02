"""Replay speed and joint targets through the production actuator controllers."""

from simulacrum.robot import VectorSim


class EncoderReplay(VectorSim):
    # Recorded outputs are proxy targets. Bypass command transport and trajectory
    # generation only. _write_controls still applies the stock motor physics.
    command = None

    def _delayed_command(self):
        if self.command is None:
            return super()._delayed_command()
        return self.command
