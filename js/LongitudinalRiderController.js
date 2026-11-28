/**
 * LongitudinalRiderController.js
 * Speed Profile Tracking + Aero/Grade Feedforward + Trail-Braking Friction-Ellipse Limiter
 */
export class LongitudinalRiderController {
  constructor(bikeModel, params = {}) {
    this.bike = bikeModel;
    this.p = Object.assign({
      kpSpeed: 2.4,            // [m/s^2 per m/s] Proportional speed error gain
      kiSpeed: 0.45,           // [m/s^2 per m] Integral speed error gain
      brakeBiasUpright: 0.72,  // [-] Front brake bias when upright (phi = 0)
      brakeBiasLeanShift: 0.25,// [-] Shift toward rear brake at max lean
      maxLeanRefDeg: 42.0,     // [deg] Reference lean angle for trail-braking scaling
      gripMargin: 0.90,        // [-] Safety margin inside mu * Fz friction circle (0.90 = 90%)
      aeroCdA: 0.32,           // [m^2] Motorcycle + rider drag area
      airDensity: 1.225,       // [kg/m^3]
      rollingRes: 0.015        // [-] Rolling resistance coefficient
    }, params);

    this.integralErr = 0.0;
  }

  reset() {
    this.integralErr = 0.0;
  }

  /**
   * Compute lean-limited { throttle, brakeF, brakeR, gripLimitInfo }
   */
  update(dt, state, goalSpeed, roadPitch = 0.0) {
    const p = this.p;
    const bp = this.bike.p;
    const tel = this.bike.telemetry || {};

    const phi = state[3];
    const vx = state[9];
    const vy = state[10];
    const v = Math.hypot(vx, vy);

    // 1. Speed PI + Feedforward Acceleration Request [m/s^2]
    const speedErr = goalSpeed - v;

    // Anti-windup: only integrate when error is small or not saturated
    if (Math.abs(speedErr) < 6.0) {
      this.integralErr = Math.max(-8.0, Math.min(8.0, this.integralErr + speedErr * dt));
    }

    const m_tot = bp.m_b + bp.m_f + bp.m_r;
    const F_aero = 0.5 * p.airDensity * p.aeroCdA * v * v;
    const F_roll = p.rollingRes * m_tot * bp.g * Math.cos(phi);
    const F_grade = m_tot * bp.g * Math.sin(roadPitch);
    const a_ff = (F_aero + F_roll + F_grade) / m_tot;

    const a_cmd = a_ff + p.kpSpeed * speedErr + p.kiSpeed * this.integralErr;

    // 2. Friction-Ellipse Remaining Longitudinal Grip Calculation
    const Fz_f = Math.max(50.0, tel.Fz_f ?? (0.48 * m_tot * bp.g));
    const Fz_r = Math.max(50.0, tel.Fz_r ?? (0.52 * m_tot * bp.g));
    const Fy_f = Math.abs(tel.Fy_f ?? (Fz_f * Math.tan(phi)));
    const Fy_r = Math.abs(tel.Fy_r ?? (Fz_r * Math.tan(phi)));

    const mu_f = bp.mu0 * (1.0 - bp.k_mu * Fz_f) * p.gripMargin;
    const mu_r = bp.mu0 * (1.0 - bp.k_mu * Fz_r) * p.gripMargin;

    // Lateral utilization fraction eta_y = |Fy| / (mu * Fz)
    const eta_yf = Math.min(0.96, Fy_f / Math.max(10.0, mu_f * Fz_f));
    const eta_yr = Math.min(0.96, Fy_r / Math.max(10.0, mu_r * Fz_r));

    // Remaining longitudinal force capacity Fx_max = mu * Fz * sqrt(1 - eta_y^2)
    const Fx_max_f = mu_f * Fz_f * Math.sqrt(Math.max(0.0, 1.0 - eta_yf * eta_yf));
    const Fx_max_r = mu_r * Fz_r * Math.sqrt(Math.max(0.0, 1.0 - eta_yr * eta_yr));

    let throttle = 0.0;
    let brakeF = 0.0;
    let brakeR = 0.0;

    if (a_cmd >= 0.0) {
      // --- ACCELERATION / CORNER EXIT ---
      const F_req = a_cmd * m_tot;
      const F_capped = Math.min(F_req, Fx_max_r);

      const Rr = bp.R0_r + bp.rc_r;
      const tau_req = F_capped * Rr;
      const gRatio = this.bike.drivetrain
        ? bp.primaryRatio * bp.finalDriveRatio * this.bike.drivetrain.p.gearRatios[this.bike.drivetrain.gear - 1]
        : 5.5;
      const maxWheelTorque = bp.maxTorque * gRatio * bp.drivetrainEff;

      throttle = Math.max(0.0, Math.min(1.0, tau_req / Math.max(50.0, maxWheelTorque)));
    } else {
      // --- TRAIL BRAKING / CORNER ENTRY ---
      const F_brake_req = -a_cmd * m_tot;

      // Shift brake bias smoothly toward rear as lean angle increases
      const leanNorm = Math.min(1.0, Math.abs(phi) / (p.maxLeanRefDeg * Math.PI / 180.0));
      const biasF = p.brakeBiasUpright - p.brakeBiasLeanShift * (leanNorm * leanNorm);
      const biasR = 1.0 - biasF;

      // Distribute requested braking force, then clamp each wheel to its friction ellipse
      const F_req_f = Math.min(F_brake_req * biasF, Fx_max_f);
      const F_req_r = Math.min(F_brake_req * biasR, Fx_max_r);

      const Rf = bp.R0_f + bp.rc_f;
      const Rr = bp.R0_r + bp.rc_r;

      brakeF = Math.max(0.0, Math.min(1.0, (F_req_f * Rf) / bp.maxBrakeFront));
      brakeR = Math.max(0.0, Math.min(1.0, (F_req_r * Rr) / bp.maxBrakeRear));
    }

    return {
      throttle,
      brakeF,
      brakeR,
      debug: {
        a_cmd,
        eta_yf: eta_yf * 100,
        eta_yr: eta_yr * 100,
        Fx_max_f,
        Fx_max_r
      }
    };
  }
}
