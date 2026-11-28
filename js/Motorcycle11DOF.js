/**
 * Motorcycle11DOF.js
 * Nonlinear 11-DOF Motorcycle Dynamics Model in ISO 8855 (+X fwd, +Y left, +Z up)
 * Features:
 *  - Front telescopic fork & rear swingarm suspension
 *  - Toroidal cross-section tires with contact patch migration
 *  - Combined-slip brush tire model with camber thrust & relaxation length
 *  - Full 3D gyroscopic & steer-axis force projections
 */

 import { MotorcycleDrivetrain } from './MotorcycleDrivetrain.js';
// Inside constructor: this.drivetrain = new MotorcycleDrivetrain(this.p);
// Inside reset():      if (this.drivetrain) this.drivetrain.reset();
// Inside step():       this.drivetrain.updateShiftLogic(dt, this.state[19], u.throttle);
// Inside derivatives():
//   const tau_drive = this.drivetrain.computeRearWheelTorque(omega_r, throttle);
//   Include `gear: this.drivetrain.gear, rpm: Math.round(this.drivetrain.rpm)` in _latestTelemetry

export class Motorcycle11DOF {
  constructor(params = {}) {
    // --- Geometry & Mass Parameters (Defaults: ~200kg Sport/Naked Bike + 75kg Rider) ---
    this.p = Object.assign({
      // Sprung chassis + rider (Body B, origin at swingarm pivot)
      m_b: 225.0,          // [kg] Sprung mass (frame + engine + rider)
      Ixx_b: 24.0,         // [kg*m^2] Roll inertia
      Iyy_b: 58.0,         // [kg*m^2] Pitch inertia
      Izz_b: 52.0,         // [kg*m^2] Yaw inertia
      Ixz_b: 3.5,          // [kg*m^2] Product of inertia
      x_cg_b: 0.48,        // [m] CG forward of swingarm pivot
      z_cg_b: 0.42,        // [m] CG above swingarm pivot

      // Front steered assembly (Body F)
      m_f: 22.0,           // [kg] Fork + triple clamps + handlebars + front wheel
      Izz_f: 0.85,         // [kg*m^2] Steer inertia about steer axis
      x_h: 0.92,           // [m] Steer head X from swingarm pivot
      z_h: 0.62,           // [m] Steer head Z from swingarm pivot
      lambda: 0.4189,      // [rad] Caster/rake angle (~24 deg)
      L_f0: 0.72,          // [m] Nominal fork length along steer axis
      d_f: 0.032,          // [m] Triple-clamp fork offset

      // Rear swingarm + rear wheel
      m_r: 28.0,           // [kg] Unsprung rear wheel + swingarm
      L_s: 0.56,           // [m] Swingarm length
      beta_s0: 0.16,       // [rad] Nominal swingarm angle below horizontal (~9.2 deg)

      // Wheels & Toroidal Tires
      R0_f: 0.245,         // [m] Front carcass major radius
      rc_f: 0.060,         // [m] Front tire crown radius (R_total = 0.305 m)
      Jyy_f: 0.62,         // [kg*m^2] Front wheel spin inertia
      R0_r: 0.230,         // [m] Rear carcass major radius
      rc_r: 0.085,         // [m] Rear tire crown radius (R_total = 0.315 m)
      Jyy_r: 0.88,         // [kg*m^2] Rear wheel spin inertia

      // Suspension (Front Fork & Rear Swingarm)
      k_f: 18500.0,        // [N/m] Front fork spring rate (both legs)
      c_f_comp: 1400.0,    // [N*s/m] Front compression damping
      c_f_reb: 1900.0,     // [N*s/m] Front rebound damping
      s_f0: 0.038,         // [m] Static fork sag preload
      k_r_rot: 16500.0,    // [N*m/rad] Effective swingarm angular stiffness
      c_r_comp: 1100.0,    // [N*m*s/rad] Swingarm compression damping
      c_r_reb: 1500.0,     // [N*m*s/rad] Swingarm rebound damping
      beta_s_pre: 0.055,   // [rad] Static swingarm sag preload

      // Tire Stiffnesses & Brush Parameters
      kt_f: 160000.0,      // [N/m] Front tire vertical carcass stiffness
      ct_f: 450.0,         // [N*s/m] Front tire vertical damping
      kt_r: 180000.0,      // [N/m] Rear tire vertical carcass stiffness
      ct_r: 500.0,         // [N*s/m] Rear tire vertical damping
      C_kappa_f: 28000.0,  // [N] Front longitudinal slip stiffness
      C_alpha_f: 24000.0,  // [N/rad] Front cornering stiffness
      C_gamma_f: 2100.0,   // [N/rad] Front camber thrust stiffness
      C_kappa_r: 36000.0,  // [N] Rear longitudinal slip stiffness
      C_alpha_r: 31000.0,  // [N/rad] Rear cornering stiffness
      C_gamma_r: 2700.0,   // [N/rad] Rear camber thrust stiffness
      ac_f: 0.055,         // [m] Front half-contact patch length
      ac_r: 0.068,         // [m] Rear half-contact patch length
      sigma_f: 0.16,       // [m] Front tire relaxation length
      sigma_r: 0.19,       // [m] Rear tire relaxation length
      mu0: 1.15,           // [-] Peak tire-road friction coefficient
      k_mu: 2.5e-5,        // [1/N] Load sensitivity factor

      // Steering Damper & Drivetrain
      c_steer: 4.5,        // [N*m*s/rad] Steering damper
      maxDriveTorque: 420.0,   // [N*m] Max rear wheel drive torque
      maxBrakeFront: 850.0,    // [N*m] Max front brake torque
      maxBrakeRear: 420.0,     // [N*m] Max rear brake torque
      g: 9.81
    }, params);

    this.reset(15.0);
  }

  /**
   * Initialize state at equilibrium forward speed U0 [m/s]
   */
  reset(U0 = 15.0) {
    const { R0_f, rc_f, R0_r, rc_r } = this.p;
    const Rf = R0_f + rc_f;
    const Rr = R0_r + rc_r;

    // 22-element state vector:
    // [0..2]: X, Y, Z (swingarm pivot position in ISO inertial frame)
    // [3..5]: phi, theta, psi (roll, pitch, yaw)
    // [6..8]: delta, sf, beta_s (steer, fork compression, swingarm angle)
    // [9..11]: vx, vy, vz (inertial velocity of swingarm pivot)
    // [12..14]: p, q, r (body angular rates)
    // [15..17]: d_delta, d_sf, d_beta_s
    // [18..19]: omega_f, omega_r (wheel spin speeds)
    // [20..21]: alpha_f, alpha_r (relaxed tire slip angles)
    this.state = new Float64Array(22);
    this.state[2] = 0.42;             // Initial pivot height Z [m]
    this.state[9] = U0;               // vx [m/s]
    this.state[18] = U0 / Rf;         // omega_f [rad/s]
    this.state[19] = U0 / Rr;         // omega_r [rad/s]

    this.telemetry = {};
  }

  /**
   * Rotation matrix R_IB (Body B to Inertial I, ZYX Euler sequence)
   */
  _rotBodyToInertial(phi, theta, psi) {
    const c1 = Math.cos(psi), s1 = Math.sin(psi);
    const c2 = Math.cos(theta), s2 = Math.sin(theta);
    const c3 = Math.cos(phi), s3 = Math.sin(phi);

    return [
      [c1 * c2, c1 * s2 * s3 - s1 * c3, c1 * s2 * c3 + s1 * s3],
      [s1 * c2, s1 * s2 * s3 + c1 * c3, s1 * s2 * c3 - c1 * s3],
      [-s2,     c2 * s3,                c2 * c3]
    ];
  }

  /**
   * Rodrigues rotation of vector v around unit axis k by angle delta
   */
  _rodrigues(v, k, delta) {
    const c = Math.cos(delta), s = Math.sin(delta);
    const dot = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    const cross = [
      k[1] * v[2] - k[2] * v[1],
      k[2] * v[0] - k[0] * v[2],
      k[0] * v[1] - k[1] * v[0]
    ];
    return [
      v[0] * c + cross[0] * s + k[0] * dot * (1 - c),
      v[1] * c + cross[1] * s + k[1] * dot * (1 - c),
      v[2] * c + cross[2] * s + k[2] * dot * (1 - c)
    ];
  }

  _matVec(M, v) {
    return [
      M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
      M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
      M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2]
    ];
  }

  _cross(a, b) {
    return [
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0]
    ];
  }

  _dot(a, b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  /**
   * Combined-slip toroidal brush tire force & aligning moment calculator
   */
  _computeBrushTire(Fz, kappa, alpha, gamma, params) {
    if (Fz <= 0.0) return { Fx: 0, Fy: 0, Mz: 0, sat: 0 };

    const { C_kappa, C_alpha, C_gamma, ac, mu0, k_mu } = params;
    const mu = Math.max(0.2, mu0 * (1.0 - k_mu * Fz));
    const denom = Math.max(1e-3, mu * Fz * (1.0 + Math.max(-0.9, kappa)));

    const sx = (C_kappa * kappa) / denom;
    const sy = (C_alpha * Math.tan(alpha) + C_gamma * Math.tan(gamma)) / denom;
    const sMag = Math.hypot(sx, sy);

    if (sMag < 1e-7) return { Fx: 0, Fy: 0, Mz: 0, sat: 0 };

    let phi_brush = 1.0;
    let tp = 0.0;
    if (sMag < 3.0) {
      const s2 = sMag * sMag;
      const s3 = s2 * sMag;
      phi_brush = sMag - s2 / 3.0 + s3 / 27.0;
      const num = 1.0 - sMag + s2 / 3.0 - s3 / 27.0;
      const den = 1.0 - sMag / 3.0 + s2 / 27.0;
      tp = (ac / 3.0) * (num / den);
    }

    const F_total = mu * Fz * phi_brush;
    const Fx = F_total * (sx / sMag);
    const Fy = F_total * (sy / sMag);
    const Mz = -tp * Fy;

    return { Fx, Fy, Mz, sat: Math.min(1.0, sMag / 3.0) };
  }

  /**
   * Evaluates state derivatives dx/dt = f(x, u)
   */
  derivatives(s, u) {
    const p = this.p;
    const ds = new Float64Array(22);

    const [X, Y, Z, phi, theta, psi, delta, sf, beta_s,
           vx, vy, vz, p_rate, q_rate, r_rate, d_delta, d_sf, d_beta_s,
           omega_f, omega_r, alpha_f, alpha_r] = s;

    const { tauSteer = 0, tauLean = 0, throttle = 0, brakeF = 0, brakeR = 0 } = u;

    // 1. Kinematics: Inertial positions & Euler angle rates
    ds[0] = vx;
    ds[1] = vy;
    ds[2] = vz;

    const cPhi = Math.cos(phi), sPhi = Math.sin(phi);
    const tTheta = Math.tan(theta), cTheta = Math.max(0.1, Math.cos(theta));
    ds[3] = p_rate + (q_rate * sPhi + r_rate * cPhi) * tTheta;
    ds[4] = q_rate * cPhi - r_rate * sPhi;
    ds[5] = (q_rate * sPhi + r_rate * cPhi) / cTheta;

    ds[6] = d_delta;
    ds[7] = d_sf;
    ds[8] = d_beta_s;

    const R_IB = this._rotBodyToInertial(phi, theta, psi);
    const omega_B = [p_rate, q_rate, r_rate];
    const omega_I = this._matVec(R_IB, omega_B);
    const v_O_I = [vx, vy, vz];

    // 2. Rear Wheel & Swingarm Contact Geometry
    const ang_s = p.beta_s0 - beta_s;
    const r_Wr_B = [-p.L_s * Math.cos(ang_s), 0, -p.L_s * Math.sin(ang_s)];
    const v_Wr_rel_B = [-p.L_s * Math.sin(ang_s) * d_beta_s, 0, p.L_s * Math.cos(ang_s) * d_beta_s];
    const r_Wr_I = this._matVec(R_IB, r_Wr_B);
    const v_Wr_I = [
      v_O_I[0] + this._cross(omega_I, r_Wr_I)[0] + this._matVec(R_IB, v_Wr_rel_B)[0],
      v_O_I[1] + this._cross(omega_I, r_Wr_I)[1] + this._matVec(R_IB, v_Wr_rel_B)[1],
      v_O_I[2] + this._cross(omega_I, r_Wr_I)[2] + this._matVec(R_IB, v_Wr_rel_B)[2]
    ];

    const n_r_I = this._matVec(R_IB, [0, 1, 0]);
    const gamma_r = Math.asin(Math.max(-0.98, Math.min(0.98, -n_r_I[2])));
    const ur_r_raw = [-n_r_I[2] * n_r_I[0], -n_r_I[2] * n_r_I[1], 1.0 - n_r_I[2] * n_r_I[2]];
    const ur_r_norm = Math.max(1e-6, Math.hypot(...ur_r_raw));
    const ur_r_I = ur_r_raw.map(v => v / ur_r_norm);

    const r_Pr_Wr_I = [
      -p.R0_r * ur_r_I[0],
      -p.R0_r * ur_r_I[1],
      -p.R0_r * ur_r_I[2] - p.rc_r
    ];
    const z_Pr = Z + r_Wr_I[2] + r_Pr_Wr_I[2];
    const dz_r = Math.max(0.0, -z_Pr);
    const v_Pr_I = [
      v_Wr_I[0] + this._cross(omega_I, r_Pr_Wr_I)[0],
      v_Wr_I[1] + this._cross(omega_I, r_Pr_Wr_I)[1],
      v_Wr_I[2] + this._cross(omega_I, r_Pr_Wr_I)[2]
    ];
    const Fz_r = dz_r > 0 ? Math.max(0, p.kt_r * dz_r - p.ct_r * v_Pr_I[2]) : 0;

    // 3. Front Wheel & Telescopic Fork Contact Geometry
    const e_lam_B = [-Math.sin(p.lambda), 0, Math.cos(p.lambda)];
    const r_H_B = [p.x_h, 0, p.z_h];
    const offset_B = this._rodrigues([p.d_f * Math.cos(p.lambda), 0, p.d_f * Math.sin(p.lambda)], e_lam_B, delta);
    const Lf = p.L_f0 - sf;
    const r_Wf_B = [
      r_H_B[0] - Lf * e_lam_B[0] + offset_B[0],
      r_H_B[1] - Lf * e_lam_B[1] + offset_B[1],
      r_H_B[2] - Lf * e_lam_B[2] + offset_B[2]
    ];
    const v_Wf_rel_B = [d_sf * e_lam_B[0], d_sf * e_lam_B[1], d_sf * e_lam_B[2]];
    const r_Wf_I = this._matVec(R_IB, r_Wf_B);
    const e_lam_I = this._matVec(R_IB, e_lam_B);
    const r_H_I = this._matVec(R_IB, r_H_B);
    const omega_F_I = [
      omega_I[0] + d_delta * e_lam_I[0],
      omega_I[1] + d_delta * e_lam_I[1],
      omega_I[2] + d_delta * e_lam_I[2]
    ];
    const v_Wf_I = [
      v_O_I[0] + this._cross(omega_I, r_H_I)[0] + this._cross(omega_F_I, [r_Wf_I[0] - r_H_I[0], r_Wf_I[1] - r_H_I[1], r_Wf_I[2] - r_H_I[2]])[0] + this._matVec(R_IB, v_Wf_rel_B)[0],
      v_O_I[1] + this._cross(omega_I, r_H_I)[1] + this._cross(omega_F_I, [r_Wf_I[0] - r_H_I[0], r_Wf_I[1] - r_H_I[1], r_Wf_I[2] - r_H_I[2]])[1] + this._matVec(R_IB, v_Wf_rel_B)[1],
      v_O_I[2] + this._cross(omega_I, r_H_I)[2] + this._cross(omega_F_I, [r_Wf_I[0] - r_H_I[0], r_Wf_I[1] - r_H_I[1], r_Wf_I[2] - r_H_I[2]])[2] + this._matVec(R_IB, v_Wf_rel_B)[2]
    ];

    const n_f_B = this._rodrigues([0, 1, 0], e_lam_B, delta);
    const n_f_I = this._matVec(R_IB, n_f_B);
    const gamma_f = Math.asin(Math.max(-0.98, Math.min(0.98, -n_f_I[2])));
    const ur_f_raw = [-n_f_I[2] * n_f_I[0], -n_f_I[2] * n_f_I[1], 1.0 - n_f_I[2] * n_f_I[2]];
    const ur_f_norm = Math.max(1e-6, Math.hypot(...ur_f_raw));
    const ur_f_I = ur_f_raw.map(v => v / ur_f_norm);

    const r_Pf_Wf_I = [
      -p.R0_f * ur_f_I[0],
      -p.R0_f * ur_f_I[1],
      -p.R0_f * ur_f_I[2] - p.rc_f
    ];
    const z_Pf = Z + r_Wf_I[2] + r_Pf_Wf_I[2];
    const dz_f = Math.max(0.0, -z_Pf);
    const v_Pf_I = [
      v_Wf_I[0] + this._cross(omega_F_I, r_Pf_Wf_I)[0],
      v_Wf_I[1] + this._cross(omega_F_I, r_Pf_Wf_I)[1],
      v_Wf_I[2] + this._cross(omega_F_I, r_Pf_Wf_I)[2]
    ];
    const Fz_f = dz_f > 0 ? Math.max(0, p.kt_f * dz_f - p.ct_f * v_Pf_I[2]) : 0;

    // 4. Tire Ground Headings & Slip Kinematics
    const ex_r = this._cross(n_r_I, [0, 0, 1]);
    const ex_r_norm = Math.max(1e-6, Math.hypot(...ex_r));
    const ex_r_I = ex_r.map(v => v / ex_r_norm);
    const ey_r_I = this._cross([0, 0, 1], ex_r_I);

    const vtx_r = this._dot(v_Pr_I, ex_r_I);
    const vty_r = this._dot(v_Pr_I, ey_r_I);
    const Reff_r = p.R0_r + p.rc_r * Math.cos(gamma_r) - dz_r / 3.0;
    const kappa_r = (omega_r * Reff_r - vtx_r) / Math.max(1.0, Math.abs(vtx_r));
    const alpha_kin_r = -Math.atan2(vty_r, Math.max(1.0, Math.abs(vtx_r)));
    ds[21] = (Math.abs(vtx_r) / p.sigma_r) * (alpha_kin_r - alpha_r);

    const ex_f = this._cross(n_f_I, [0, 0, 1]);
    const ex_f_norm = Math.max(1e-6, Math.hypot(...ex_f));
    const ex_f_I = ex_f.map(v => v / ex_f_norm);
    const ey_f_I = this._cross([0, 0, 1], ex_f_I);

    const vtx_f = this._dot(v_Pf_I, ex_f_I);
    const vty_f = this._dot(v_Pf_I, ey_f_I);
    const Reff_f = p.R0_f + p.rc_f * Math.cos(gamma_f) - dz_f / 3.0;
    const kappa_f = (omega_f * Reff_f - vtx_f) / Math.max(1.0, Math.abs(vtx_f));
    const alpha_kin_f = -Math.atan2(vty_f, Math.max(1.0, Math.abs(vtx_f)));
    ds[20] = (Math.abs(vtx_f) / p.sigma_f) * (alpha_kin_f - alpha_f);

    // 5. Brush Tire Forces
    const tireR = this._computeBrushTire(Fz_r, kappa_r, alpha_r, gamma_r, {
      C_kappa: p.C_kappa_r, C_alpha: p.C_alpha_r, C_gamma: p.C_gamma_r,
      ac: p.ac_r, mu0: p.mu0, k_mu: p.k_mu
    });
    const tireF = this._computeBrushTire(Fz_f, kappa_f, alpha_f, gamma_f, {
      C_kappa: p.C_kappa_f, C_alpha: p.C_alpha_f, C_gamma: p.C_gamma_f,
      ac: p.ac_f, mu0: p.mu0, k_mu: p.k_mu
    });

    const F_tire_r_I = [
      tireR.Fx * ex_r_I[0] + tireR.Fy * ey_r_I[0],
      tireR.Fx * ex_r_I[1] + tireR.Fy * ey_r_I[1],
      Fz_r
    ];
    const F_tire_f_I = [
      tireF.Fx * ex_f_I[0] + tireF.Fy * ey_f_I[0],
      tireF.Fx * ex_f_I[1] + tireF.Fy * ey_f_I[1],
      Fz_f
    ];

    // 6. Suspension Forces & Accelerations
    const cf = d_sf >= 0 ? p.c_f_comp : p.c_f_reb;
    const F_susp_f = p.k_f * (sf + p.s_f0) + cf * d_sf;
    const F_road_along_fork = -this._dot(F_tire_f_I, e_lam_I) - p.m_f * p.g * e_lam_I[2];
    ds[16] = (F_road_along_fork - F_susp_f) / p.m_f;

    const cr = d_beta_s >= 0 ? p.c_r_comp : p.c_r_reb;
    const tau_susp_r = p.k_r_rot * (beta_s + p.beta_s_pre) + cr * d_beta_s;
    const r_Pr_O_I = [r_Wr_I[0] + r_Pr_Wr_I[0], r_Wr_I[1] + r_Pr_Wr_I[1], r_Wr_I[2] + r_Pr_Wr_I[2]];
    const M_tire_r_O_I = this._cross(r_Pr_O_I, F_tire_r_I);
    const tau_road_swing = this._dot(M_tire_r_O_I, n_r_I) - p.m_r * p.g * p.L_s * Math.cos(ang_s);
    const I_swing = p.m_r * p.L_s * p.L_s;
    ds[17] = (tau_road_swing - tau_susp_r) / I_swing;

    // 7. Total Chassis Translation & Attitude Dynamics
    const m_tot = p.m_b + p.m_f + p.m_r;
    ds[9]  = (F_tire_f_I[0] + F_tire_r_I[0]) / m_tot;
    ds[10] = (F_tire_f_I[1] + F_tire_r_I[1]) / m_tot;
    ds[11] = (F_tire_f_I[2] + F_tire_r_I[2]) / m_tot - p.g;

    // Moments about swingarm pivot O_b in Inertial Frame
    const r_Pf_O_I = [r_Wf_I[0] + r_Pf_Wf_I[0], r_Wf_I[1] + r_Pf_Wf_I[1], r_Wf_I[2] + r_Pf_Wf_I[2]];
    const r_cg_b_I = this._matVec(R_IB, [p.x_cg_b, 0, p.z_cg_b]);

    const M_grav_I = this._cross(r_cg_b_I, [0, 0, -p.m_b * p.g]);
    const M_tires_I = [
      this._cross(r_Pf_O_I, F_tire_f_I)[0] + M_tire_r_O_I[0],
      this._cross(r_Pf_O_I, F_tire_f_I)[1] + M_tire_r_O_I[1],
      this._cross(r_Pf_O_I, F_tire_f_I)[2] + M_tire_r_O_I[2] + tireF.Mz + tireR.Mz
    ];

    // Wheel gyroscopic torques: -omega_frame x (Jyy * omega_wheel * n_hat)
    const L_wf = p.Jyy_f * omega_f;
    const L_wr = p.Jyy_r * omega_r;
    const M_gyro_f_I = this._cross([L_wf * n_f_I[0], L_wf * n_f_I[1], L_wf * n_f_I[2]], omega_F_I);
    const M_gyro_r_I = this._cross([L_wr * n_r_I[0], L_wr * n_r_I[1], L_wr * n_r_I[2]], omega_I);

    // Transform total moment into Body B frame
    const M_tot_I = [
      M_grav_I[0] + M_tires_I[0] + M_gyro_f_I[0] + M_gyro_r_I[0],
      M_grav_I[1] + M_tires_I[1] + M_gyro_f_I[1] + M_gyro_r_I[1],
      M_grav_I[2] + M_tires_I[2] + M_gyro_f_I[2] + M_gyro_r_I[2]
    ];
    // Transpose of R_IB for I -> B
    const M_tot_B = [
      R_IB[0][0] * M_tot_I[0] + R_IB[1][0] * M_tot_I[1] + R_IB[2][0] * M_tot_I[2] + tauLean,
      R_IB[0][1] * M_tot_I[0] + R_IB[1][1] * M_tot_I[1] + R_IB[2][1] * M_tot_I[2],
      R_IB[0][2] * M_tot_I[0] + R_IB[1][2] * M_tot_I[1] + R_IB[2][2] * M_tot_I[2]
    ];

    // Euler rigid-body angular accelerations (with parallel-axis offset to CG)
    const Ixx = p.Ixx_b + p.m_b * p.z_cg_b * p.z_cg_b;
    const Iyy = p.Iyy_b + p.m_b * (p.x_cg_b * p.x_cg_b + p.z_cg_b * p.z_cg_b);
    const Izz = p.Izz_b + p.m_b * p.x_cg_b * p.x_cg_b;

    ds[12] = (M_tot_B[0] - (Izz - Iyy) * q_rate * r_rate) / Ixx;
    ds[13] = (M_tot_B[1] - (Ixx - Izz) * r_rate * p_rate) / Iyy;
    ds[14] = (M_tot_B[2] - (Iyy - Ixx) * p_rate * q_rate) / Izz;

    // 8. Steering Axis Dynamics
    const r_Pf_H_I = [r_Pf_O_I[0] - r_H_I[0], r_Pf_O_I[1] - r_H_I[1], r_Pf_O_I[2] - r_H_I[2]];
    const M_steer_tire_I = this._cross(r_Pf_H_I, F_tire_f_I);
    const tau_steer_tire = this._dot(M_steer_tire_I, e_lam_I) + tireF.Mz * e_lam_I[2];
    const tau_steer_gyro = this._dot(M_gyro_f_I, e_lam_I);
    const tau_steer_grav = this._dot(
      this._cross([r_Wf_I[0] - r_H_I[0], r_Wf_I[1] - r_H_I[1], r_Wf_I[2] - r_H_I[2]], [0, 0, -p.m_f * p.g]),
      e_lam_I
    );

    ds[15] = (tauSteer + tau_steer_tire + tau_steer_gyro + tau_steer_grav - p.c_steer * d_delta) / p.Izz_f;

    // 9. Wheel Spin Dynamics
    const tau_drive = Math.max(0, Math.min(1, throttle)) * p.maxDriveTorque;
    const tau_brk_f = Math.max(0, Math.min(1, brakeF)) * p.maxBrakeFront * Math.tanh(omega_f * 5.0);
    const tau_brk_r = Math.max(0, Math.min(1, brakeR)) * p.maxBrakeRear * Math.tanh(omega_r * 5.0);

    ds[18] = (-tau_brk_f - Reff_f * tireF.Fx) / p.Jyy_f;
    ds[19] = (tau_drive - tau_brk_r - Reff_r * tireR.Fx) / p.Jyy_r;

    // Cache telemetry for 100Hz CSV export & WebGL rendering
    this._latestTelemetry = {
      X, Y, Z,
      rollDeg: phi * 57.2958,
      pitchDeg: theta * 57.2958,
      yawDeg: psi * 57.2958,
      steerDeg: delta * 57.2958,
      forkCompMm: sf * 1000.0,
      swingarmDeg: beta_s * 57.2958,
      speed: Math.hypot(vx, vy),
      Fz_f, Fz_r,
      Fx_f: tireF.Fx, Fy_f: tireF.Fy,
      Fx_r: tireR.Fx, Fy_r: tireR.Fy,
      gripF: tireF.sat * 100,
      gripR: tireR.sat * 100
    };

    return ds;
  }

  /**
   * 4th-Order Runge-Kutta Integration Step (call at 500 Hz -> dt = 0.002)
   */
  step(dt, u) {
    const s0 = this.state;
    const n = s0.length;
    const sTemp = new Float64Array(n);

    const k1 = this.derivatives(s0, u);

    for (let i = 0; i < n; i++) sTemp[i] = s0[i] + 0.5 * dt * k1[i];
    const k2 = this.derivatives(sTemp, u);

    for (let i = 0; i < n; i++) sTemp[i] = s0[i] + 0.5 * dt * k2[i];
    const k3 = this.derivatives(sTemp, u);

    for (let i = 0; i < n; i++) sTemp[i] = s0[i] + dt * k3[i];
    const k4 = this.derivatives(sTemp, u);

    for (let i = 0; i < n; i++) {
      s0[i] += (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }

    // Physical bump-stop clamps for suspension & steering
    s0[6] = Math.max(-0.65, Math.min(0.65, s0[6]));   // +/- 37 deg steer lock
    s0[7] = Math.max(-0.02, Math.min(0.13, s0[7]));   // Fork travel limits [m]
    s0[8] = Math.max(-0.08, Math.min(0.22, s0[8]));   // Swingarm travel limits [rad]

    this.telemetry = this._latestTelemetry;
    return this.telemetry;
  }
}
