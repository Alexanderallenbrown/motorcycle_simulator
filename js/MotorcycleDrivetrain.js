/**
 * MotorcycleDrivetrain.js
 * 6-Speed Sequential Gearbox + Engine Torque Curve + Quickshifter
 * Compatible with ME377_Simulator INI parameters
 */
export class MotorcycleDrivetrain {
  constructor(params = {}) {
    this.p = Object.assign({
      maxTorque: 115.0,        // [N*m] Peak engine crank torque
      peakTorqueRPM: 8500.0,   // [rpm] RPM at peak torque
      redlineRPM: 13500.0,     // [rpm] Engine rev limiter
      idleRPM: 1300.0,         // [rpm] Idle speed
      upshiftRPM: 11800.0,     // [rpm] Auto-upshift threshold
      downshiftRPM: 5200.0,    // [rpm] Auto-downshift threshold
      engineBrakeTorque: 18.0, // [N*m] Closed-throttle engine braking
      primaryRatio: 1.85,      // [-] Crank-to-clutch reduction
      finalDriveRatio: 2.65,   // [-] Sprocket ratio (e.g., 16T / 42T)
      gearRatios: [2.75, 2.05, 1.68, 1.44, 1.28, 1.15], // Gears 1..6
      drivetrainEff: 0.92,     // [-] Chain & gearbox efficiency
      shiftCutTime: 0.08       // [s] Quickshifter ignition cut duration
    }, params);

    this.reset();
  }

  reset() {
    this.gear = 1;             // 1..6
    this.rpm = this.p.idleRPM;
    this.shiftTimer = 0.0;     // > 0 during active gear change
  }

  /**
   * Update gear selection & shift timer at physics rate (dt = 0.002s)
   */
  updateShiftLogic(dt, omega_r, throttle) {
    if (this.shiftTimer > 0.0) {
      this.shiftTimer = Math.max(0.0, this.shiftTimer - dt);
      return;
    }

    const totalRatio = this.p.primaryRatio * this.p.finalDriveRatio * this.p.gearRatios[this.gear - 1];
    const wheelRPM = Math.max(0.0, (omega_r * 30.0) / Math.PI) * totalRatio;
    this.rpm = Math.max(this.p.idleRPM, wheelRPM);

    // Auto-upshift under acceleration
    if (this.rpm > this.p.upshiftRPM && this.gear < 6 && throttle > 0.2) {
      this.gear++;
      this.shiftTimer = this.p.shiftCutTime;
    }
    // Auto-downshift under deceleration
    else if (this.rpm < this.p.downshiftRPM && this.gear > 1 && throttle < 0.4) {
      this.gear--;
      this.shiftTimer = this.p.shiftCutTime * 0.6;
    }
  }

  /**
   * Compute rear wheel drive/engine-braking torque [N*m]
   */
  computeRearWheelTorque(omega_r, throttle) {
    const p = this.p;
    const gRatio = p.gearRatios[this.gear - 1];
    const totalRatio = p.primaryRatio * p.finalDriveRatio * gRatio;

    const rawRPM = Math.max(0.0, (omega_r * 30.0) / Math.PI) * totalRatio;
    this.rpm = Math.max(p.idleRPM, rawRPM);

    // Rev-limiter & quickshifter cut
    if (this.rpm >= p.redlineRPM || this.shiftTimer > 0.0) {
      return -p.engineBrakeTorque * totalRatio * 0.5;
    }

    // Parabolic wide-open-throttle (WOT) torque curve
    const rpmNorm = (this.rpm - p.peakTorqueRPM) / p.peakTorqueRPM;
    const wotTorque = Math.max(0.2 * p.maxTorque, p.maxTorque * (1.0 - 0.55 * rpmNorm * rpmNorm));

    // Interpolate between engine braking (throttle = 0) and WOT (throttle = 1)
    const uTh = Math.max(0.0, Math.min(1.0, throttle));
    const engineBrake = -p.engineBrakeTorque * Math.tanh(rawRPM / 2500.0);
    const crankTorque = engineBrake * (1.0 - uTh) + wotTorque * uTh;

    return crankTorque * totalRatio * p.drivetrainEff;
  }
}
