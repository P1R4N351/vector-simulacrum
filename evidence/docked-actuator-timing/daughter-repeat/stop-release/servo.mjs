// Isolate when existing hold power is cleared; keep the canonical profile,
// encoder publication, contact model and numerical parameters.
import {VectorSim} from "../../../../web/src/sim/robot.js";

export class DelayedLiftReset extends VectorSim {
  _retargetLift() {
    if (this._liftInPos) this.resetOnNewServoCommand = true;
    this._liftInPos = false;
  }
  _writeLift(command) {
    if (this.resetOnNewServoCommand && command !== this._liftServoCmd) {
      this._liftErrorSum = 0;
      this.resetOnNewServoCommand = false;
    }
    super._writeLift(command);
  }
}
