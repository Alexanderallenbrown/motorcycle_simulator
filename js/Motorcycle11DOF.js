/**
 * Motorcycle11DOF.js
 * Publication-Grade Nonlinear 11-DOF Motorcycle Dynamics Model (ISO 8855)
 *
 * Key Features:
 *  - Full 11x11 configuration-dependent coupled Lagrangian mass matrix M(q)
 *  - Off-diagonal chassis product of inertia (Ixz_b) & 3D front assembly inertia
 *  - Front telescopic fork & rear swingarm suspension with asymmetric damping
 *  - Toroidal cross-section tires with lateral contact patch migration
 *  - Combined-slip brush tire model with camber thrust & relaxation length
 *  - Aerodynamic drag, downforce/lift, and pitching moment at center of pressure
 *  - 3D road elevation Z(X, Y) and surface normal contact queries
 *  - Integrated 6-speed sequential gearbox (MotorcycleDrivetrain)
 */
import { MotorcycleDrivetrain } from './MotorcycleDrivetrain.js';

export class Motorcycle11DOF {
  constructor(params = {}) {
    this.p = Object.assign({
      // Sprung chassis + rider (Body B, origin at swingarm pivot)
      m_b: 225.0,          // [kg] Sprung mass (frame + engine + rider)
      Ixx_b: 24.0,         // [kg*m^2] Roll inertia
      Iyy_b: 58.0,         // [kg*m^2] Pitch inertia
      Izz_b: 52.0,         // [kg*m^2] Yaw inertia
      Ixz_b: 3.5,          // [kg*m^2] XZ product of inertia
      x_cg_b: 0.48,        // [m] CG forward of swingarm pivot
      z_cg_b: 0.42,        // [m] CG above swingarm pivot

      // Front steered assembly (Body F)
      m_f: 22.0,           // [kg] Fork + triple clamps + handlebars + front wheel
      Ixx_f: 1.20,         // [kg*m^2] Front assembly transverse inertia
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
      rollingRes: 0.014,   // [-] Tire rolling resistance coefficient

      // Aerodynamics (Applied at Center of Pressure in Body B)
      aeroCdA: 0.32,       // [m^2] Drag area Cd * A
      aeroClA: -0.04,      // [m^2] Lift area Cl * A (negative = slight downforce)
      airDensity: 1.225,   // [kg/m^3]
      x_cp_b: 0.55,        // [m] Center of pressure X from swingarm pivot
      z_cp_b: 0.52,        // [m] Center of pressure Z from swingarm pivot

      // Steering Damper & Brakes
      c_steer: 4.5,        // [N*m*s/rad] Steering damper
      maxBrakeFront: 850.0,// [N*m] Max front brake torque
      maxBrakeRear: 420.0, // [N*m] Max rear brake torque
      g: 9.81
    }, params);

    this.drivetrain = new MotorcycleDrivetrain(this.p);
    this.roadPoints = null;
    this.reset(15.0);
  }

  /**
   * Attach 3D road centerline [{station, X, Y, Z}, ...] for elevation & grade queries
   */
  setRoadPoints(pts) {
    this.roadPoints = Array.isArray(pts) && pts.length >= 2 ? pts : null;
  }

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
    const z0 = this._queryRoadSurface(0, 0).Z + 0.42;
    this.state[2] = z0;
    this.state[9] = U0;
    this.state[18] = U0 / Rf;
    this.state[19] = U0 / Rr;

    if (this.drivetrain) this.drivetrain.reset();
    this.telemetry = {};
  }

  /**
   * Query 3D road elevation Z_road(X, Y) and unit surface normal n_road(X, Y)
   */
  _queryRoadSurface(X, Y) {
    const pts = this.roadPoints;
    if (!pts || pts.length < 2) {
      return { Z: 0.0, normal: [0, 0, 1], grade: 0.0 };
    }

    let bestDistSq = Infinity;
    let bestSeg = 0;
    let bestT = 0.0;

    for (let i = 0; i < pts.length - 1; i++) {
      const p0 = pts[i];
      const p1 = pts[i + 1];
      const dx = p1.X - p0.X;
      const dy = p1.Y - p0.Y;
      const lenSq = Math.max(1e-6, dx * dx + dy * dy);
      const t = Math.max(0.0, Math.min(1.0, ((X - p0.X) * dx + (Y - p0.Y) * dy) / lenSq));
      const px = p0.X + t * dx;
      const py = p0.Y + t * dy;
      const dSq = (X - px) * (X - px) + (Y - py) * (Y - py);
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestSeg = i;
        bestT = t;
      }
    }

    const p0 = pts[bestSeg];
    const p1 = pts[bestSeg + 1];
    const Z = p0.Z + bestT * (p1.Z - p0.Z);

    const dx = p1.X - p0.X;
    const dy = p1.Y - p0.Y;
    const dz = p1.Z - p0.Z;
    const horizLen = Math.max(1e-4, Math.hypot(dx, dy));
    const grade = Math.atan2(dz, horizLen);

    // Road tangent t_hat and left-banked horizontal vector l_hat
    const tx = dx / horizLen;
    const ty = dy / horizLen;
    const tz = dz / horizLen;
    const tNorm = Math.hypot(tx, ty, tz);
    const tHat = [tx / tNorm, ty / tNorm, tz / tNorm];
    const lHat = [-ty, tx, 0];
    const nRaw = this._cross(tHat, lHat);
    const nNorm = Math.max(1e-6, Math.hypot(...nRaw));

    return {
      Z,
      normal: [nRaw[0] / nNorm, nRaw[1] / nNorm, nRaw[2] / nNorm],
      grade
    };
  }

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

  _matTVec(M, v) {
    return [
      M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2],
      M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2],
      M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2]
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
   * Solve dense N x N linear system M * x = b via Gaussian elimination with partial pivoting
   */
  _solveLinearSystem(M, b, N) {
    const A = new Float64Array(M);
    const rhs = new Float64Array(b);

    for (let col = 0; col < N; col++) {
      let pivot = col;
      let maxVal = Math.abs(A[col * N + col]);
      for (let row = col + 1; row < N; row++) {
        const val = Math.abs(A[row * N + col]);
        if (val > maxVal) { maxVal = val; pivot = row; }
      }
      if (maxVal < 1e-12) continue;

      if (pivot !== col) {
        for (let k = col; k < N; k++) {
          const tmp = A[col * N + k];
          A[col * N + k] = A[pivot * N + k];
          A[pivot * N + k] = tmp;
        }
        const tmpB = rhs[col];
        rhs[col] = rhs[pivot];
        rhs[pivot] = tmpB;
      }

      const diag = A[col * N + col];
      for (let row = col + 1; row < N; row++) {
        const factor = A[row * N + col] / diag;
        for (let k = col + 1; k < N; k++) {
          A[row * N + k] -= factor * A[col * N + k];
        }
        rhs[row] -= factor * rhs[col];
      }
    }

    const x = new Float64Array(N);
    for (let i = N - 1; i >= 0; i--) {
      let sum = rhs[i];
      for (let j = i + 1; j < N; j++) {
        sum -= A[i * N + j] * x[j];
      }
      x[i] = sum / (Math.abs(A[i * N + i]) > 1e-12 ? A[i * N + i] : 1.0);
    }
    return x;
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
   * Evaluates state derivatives dx/dt = f(x, u) via coupled 11x11 Lagrangian dynamics
   */
  derivatives(s, u) {
    const p = this.p;
    const ds = new Float64Array(22);

    const [X, Y, Z, phi, theta, psi, delta, sf, beta_s,
           vx, vy, vz, p_rate, q_rate, r_rate, d_delta, d_sf, d_beta_s,
           omega_f, omega_r, alpha_f, alpha_r] = s;

    const { tauSteer = 0, tauLean = 0, throttle = 0, brakeF = 0, brakeR = 0 } = u;

    // 1. First-order Kinematics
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

    // 2. Rear Wheel & Swingarm Kinematics
    const ang_s = p.beta_s0 - beta_s;
    const r_Wr_B = [-p.L_s * Math.cos(ang_s), 0, -p.L_s * Math.sin(ang_s)];
    const dr_Wr_dbeta_B = [-p.L_s * Math.sin(ang_s), 0, p.L_s * Math.cos(ang_s)];
    const v_Wr_rel_B = dr_Wr_dbeta_B.map(c => c * d_beta_s);

    const r_Wr_I = this._matVec(R_IB, r_Wr_B);
    const dr_Wr_dbeta_I = this._matVec(R_IB, dr_Wr_dbeta_B);
    const v_Wr_I = [
      v_O_I[0] + this._cross(omega_I, r_Wr_I)[0] + this._matVec(R_IB, v_Wr_rel_B)[0],
      v_O_I[1] + this._cross(omega_I, r_Wr_I)[1] + this._matVec(R_IB, v_Wr_rel_B)[1],
      v_O_I[2] + this._cross(omega_I, r_Wr_I)[2] + this._matVec(R_IB, v_Wr_rel_B)[2]
    ];

    const roadR = this._queryRoadSurface(X + r_Wr_I[0], Y + r_Wr_I[1]);
    const n_road_r = roadR.normal;

    const n_r_I = this._matVec(R_IB, [0, 1, 0]);
    const gamma_r = Math.asin(Math.max(-0.98, Math.min(0.98, -this._dot(n_r_I, n_road_r))));
    const nDotRoad_r = this._dot(n_road_r, n_r_I);
    const ur_r_raw = [
      n_road_r[0] - nDotRoad_r * n_r_I[0],
      n_road_r[1] - nDotRoad_r * n_r_I[1],
      n_road_r[2] - nDotRoad_r * n_r_I[2]
    ];
    const ur_r_norm = Math.max(1e-6, Math.hypot(...ur_r_raw));
    const ur_r_I = ur_r_raw.map(v => v / ur_r_norm);

    const r_Pr_Wr_I = [
      -p.R0_r * ur_r_I[0] - p.rc_r * n_road_r[0],
      -p.R0_r * ur_r_I[1] - p.rc_r * n_road_r[1],
      -p.R0_r * ur_r_I[2] - p.rc_r * n_road_r[2]
    ];
    const z_Pr_rel = (Z + r_Wr_I[2] + r_Pr_Wr_I[2]) - roadR.Z;
    const dz_r = Math.max(0.0, -z_Pr_rel);
    const v_Pr_I = [
      v_Wr_I[0] + this._cross(omega_I, r_Pr_Wr_I)[0],
      v_Wr_I[1] + this._cross(omega_I, r_Pr_Wr_I)[1],
      v_Wr_I[2] + this._cross(omega_I, r_Pr_Wr_I)[2]
    ];
    const v_normal_r = this._dot(v_Pr_I, n_road_r);
    const Fz_r = dz_r > 0 ? Math.max(0, p.kt_r * dz_r - p.ct_r * v_normal_r) : 0;

    // 3. Front Wheel & Telescopic Fork Kinematics
    const e_lam_B = [-Math.sin(p.lambda), 0, Math.cos(p.lambda)];
    const r_H_B = [p.x_h, 0, p.z_h];
    const offset_B = this._rodrigues([p.d_f * Math.cos(p.lambda), 0, p.d_f * Math.sin(p.lambda)], e_lam_B, delta);
    const Lf = p.L_f0 - sf;
    const r_Wf_B = [
      r_H_B[0] - Lf * e_lam_B[0] + offset_B[0],
      r_H_B[1] - Lf * e_lam_B[1] + offset_B[1],
      r_H_B[2] - Lf * e_lam_B[2] + offset_B[2]
    ];
    const dr_Wf_dsf_B = e_lam_B;
    const v_Wf_rel_B = dr_Wf_dsf_B.map(c => c * d_sf);

    const r_Wf_I = this._matVec(R_IB, r_Wf_B);
    const dr_Wf_dsf_I = this._matVec(R_IB, dr_Wf_dsf_B);
    const e_lam_I = this._matVec(R_IB, e_lam_B);
    const r_H_I = this._matVec(R_IB, r_H_B);
    const r_Wf_H_I = [r_Wf_I[0] - r_H_I[0], r_Wf_I[1] - r_H_I[1], r_Wf_I[2] - r_H_I[2]];

    const omega_F_I = [
      omega_I[0] + d_delta * e_lam_I[0],
      omega_I[1] + d_delta * e_lam_I[1],
      omega_I[2] + d_delta * e_lam_I[2]
    ];
    const v_Wf_I = [
      v_O_I[0] + this._cross(omega_I, r_H_I)[0] + this._cross(omega_F_I, r_Wf_H_I)[0] + this._matVec(R_IB, v_Wf_rel_B)[0],
      v_O_I[1] + this._cross(omega_I, r_H_I)[1] + this._cross(omega_F_I, r_Wf_H_I)[1] + this._matVec(R_IB, v_Wf_rel_B)[1],
      v_O_I[2] + this._cross(omega_I, r_H_I)[2] + this._cross(omega_F_I, r_Wf_H_I)[2] + this._matVec(R_IB, v_Wf_rel_B)[2]
    ];

    const roadF = this._queryRoadSurface(X + r_Wf_I[0], Y + r_Wf_I[1]);
    const n_road_f = roadF.normal;

    const n_f_B = this._rodrigues([0, 1, 0], e_lam_B, delta);
    const n_f_I = this._matVec(R_IB, n_f_B);
    const gamma_f = Math.asin(Math.max(-0.98, Math.min(0.98, -this._dot(n_f_I, n_road_f))));
    const nDotRoad_f = this._dot(n_road_f, n_f_I);
    const ur_f_raw = [
      n_road_f[0] - nDotRoad_f * n_f_I[0],
      n_road_f[1] - nDotRoad_f * n_f_I[1],
      n_road_f[2] - nDotRoad_f * n_f_I[2]
    ];
    const ur_f_norm = Math.max(1e-6, Math.hypot(...ur_f_raw));
    const ur_f_I = ur_f_raw.map(v => v / ur_f_norm);

    const r_Pf_Wf_I = [
      -p.R0_f * ur_f_I[0] - p.rc_f * n_road_f[0],
      -p.R0_f * ur_f_I[1] - p.rc_f * n_road_f[1],
      -p.R0_f * ur_f_I[2] - p.rc_f * n_road_f[2]
    ];
    const z_Pf_rel = (Z + r_Wf_I[2] + r_Pf_Wf_I[2]) - roadF.Z;
    const dz_f = Math.max(0.0, -z_Pf_rel);
    const v_Pf_I = [
      v_Wf_I[0] + this._cross(omega_F_I, r_Pf_Wf_I)[0],
      v_Wf_I[1] + this._cross(omega_F_I, r_Pf_Wf_I)[1],
      v_Wf_I[2] + this._cross(omega_F_I, r_Pf_Wf_I)[2]
    ];
    const v_normal_f = this._dot(v_Pf_I, n_road_f);
    const Fz_f = dz_f > 0 ? Math.max(0, p.kt_f * dz_f - p.ct_f * v_normal_f) : 0;

    // 4. Tire Ground Headings & Slip Kinematics (Tangent to 3D Road Surface)
    const ex_r = this._cross(n_r_I, n_road_r);
    const ex_r_norm = Math.max(1e-6, Math.hypot(...ex_r));
    const ex_r_I = ex_r.map(v => v / ex_r_norm);
    const ey_r_I = this._cross(n_road_r, ex_r_I);

    const vtx_r = this._dot(v_Pr_I, ex_r_I);
    const vty_r = this._dot(v_Pr_I, ey_r_I);
    const Reff_r = p.R0_r + p.rc_r * Math.cos(gamma_r) - dz_r / 3.0;
    const kappa_r = (omega_r * Reff_r - vtx_r) / Math.max(1.0, Math.abs(vtx_r));
    const alpha_kin_r = -Math.atan2(vty_r, Math.max(1.0, Math.abs(vtx_r)));
    ds[21] = (Math.abs(vtx_r) / p.sigma_r) * (alpha_kin_r - alpha_r);

    const ex_f = this._cross(n_f_I, n_road_f);
    const ex_f_norm = Math.max(1e-6, Math.hypot(...ex_f));
    const ex_f_I = ex_f.map(v => v / ex_f_norm);
    const ey_f_I = this._cross(n_road_f, ex_f_I);

    const vtx_f = this._dot(v_Pf_I, ex_f_I);
    const vty_f = this._dot(v_Pf_I, ey_f_I);
    const Reff_f = p.R0_f + p.rc_f * Math.cos(gamma_f) - dz_f / 3.0;
    const kappa_f = (omega_f * Reff_f - vtx_f) / Math.max(1.0, Math.abs(vtx_f));
    const alpha_kin_f = -Math.atan2(vty_f, Math.max(1.0, Math.abs(vtx_f)));
    ds[20] = (Math.abs(vtx_f) / p.sigma_f) * (alpha_kin_f - alpha_f);

    // 5. Brush Tire Forces + Rolling Resistance
    const tireR = this._computeBrushTire(Fz_r, kappa_r, alpha_r, gamma_r, {
      C_kappa: p.C_kappa_r, C_alpha: p.C_alpha_r, C_gamma: p.C_gamma_r,
      ac: p.ac_r, mu0: p.mu0, k_mu: p.k_mu
    });
    const tireF = this._computeBrushTire(Fz_f, kappa_f, alpha_f, gamma_f, {
      C_kappa: p.C_kappa_f, C_alpha: p.C_alpha_f, C_gamma: p.C_gamma_f,
      ac: p.ac_f, mu0: p.mu0, k_mu: p.k_mu
    });

    const F_rr_r = -p.rollingRes * Fz_r * Math.tanh(vtx_r * 2.0);
    const F_rr_f = -p.rollingRes * Fz_f * Math.tanh(vtx_f * 2.0);

    const F_tire_r_I = [
      (tireR.Fx + F_rr_r) * ex_r_I[0] + tireR.Fy * ey_r_I[0] + Fz_r * n_road_r[0],
      (tireR.Fx + F_rr_r) * ex_r_I[1] + tireR.Fy * ey_r_I[1] + Fz_r * n_road_r[1],
      (tireR.Fx + F_rr_r) * ex_r_I[2] + tireR.Fy * ey_r_I[2] + Fz_r * n_road_r[2]
    ];
    const F_tire_f_I = [
      (tireF.Fx + F_rr_f) * ex_f_I[0] + tireF.Fy * ey_f_I[0] + Fz_f * n_road_f[0],
      (tireF.Fx + F_rr_f) * ex_f_I[1] + tireF.Fy * ey_f_I[1] + Fz_f * n_road_f[1],
      (tireF.Fx + F_rr_f) * ex_f_I[2] + tireF.Fy * ey_f_I[2] + Fz_f * n_road_f[2]
    ];

    // 6. Aerodynamic Forces & Moments at Center of Pressure
    const v_speed = Math.hypot(vx, vy, vz);
    const q_dyn = 0.5 * p.airDensity * v_speed;
    const F_aero_I = v_speed > 0.1
      ? [-q_dyn * p.aeroCdA * vx, -q_dyn * p.aeroCdA * vy, q_dyn * p.aeroClA * v_speed]
      : [0, 0, 0];
    const r_cp_I = this._matVec(R_IB, [p.x_cp_b, 0, p.z_cp_b]);
    const M_aero_I = this._cross(r_cp_I, F_aero_I);

    // 7. Assemble Coupled 11x11 Lagrangian Mass Matrix M(q) & Generalized Force Vector Q
    // Generalized accelerations: [ax, ay, az, dp, dq, dr, dd_delta, dd_sf, dd_beta_s, d_omega_f, d_omega_r]
    const N = 11;
    const M = new Float64Array(N * N);
    const Q = new Float64Array(N);

    const m_tot = p.m_b + p.m_f + p.m_r;
    const r_cg_b_B = [p.x_cg_b, 0, p.z_cg_b];
    const r_cg_b_I = this._matVec(R_IB, r_cg_b_B);

    // Total system first mass moment about O_b in Body B
    const mr_tot_B = [
      p.m_b * r_cg_b_B[0] + p.m_f * r_Wf_B[0] + p.m_r * r_Wr_B[0],
      p.m_b * r_cg_b_B[1] + p.m_f * r_Wf_B[1] + p.m_r * r_Wr_B[1],
      p.m_b * r_cg_b_B[2] + p.m_f * r_Wf_B[2] + p.m_r * r_Wr_B[2]
    ];

    // Block (0..2, 0..2): Total translational mass m_tot * I_3
    M[0 * N + 0] = m_tot;
    M[1 * N + 1] = m_tot;
    M[2 * N + 2] = m_tot;

    // Block (0..2, 3..5): Translation-rotation coupling -R_IB * [mr_tot_B]_x
    const skew_mr_B = [
      [0, -mr_tot_B[2], mr_tot_B[1]],
      [mr_tot_B[2], 0, -mr_tot_B[0]],
      [-mr_tot_B[1], mr_tot_B[0], 0]
    ];
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        let sum = 0;
        for (let k = 0; k < 3; k++) sum -= R_IB[i][k] * skew_mr_B[k][j];
        M[i * N + (3 + j)] = sum;
        M[(3 + j) * N + i] = sum; // Symmetry
      }
    }

    // Translation-suspension/steer coupling:
    // delta -> m_f * (e_lam_I x r_Wf_H_I)
    const J_Wf_delta_I = this._cross(e_lam_I, r_Wf_H_I);
    for (let i = 0; i < 3; i++) {
      M[i * N + 6] = p.m_f * J_Wf_delta_I[i];
      M[6 * N + i] = M[i * N + 6];

      M[i * N + 7] = p.m_f * dr_Wf_dsf_I[i];
      M[7 * N + i] = M[i * N + 7];

      M[i * N + 8] = p.m_r * dr_Wr_dbeta_I[i];
      M[8 * N + i] = M[i * N + 8];
    }

    // Block (3..5, 3..5): Composite rotational inertia tensor in Body B (including Ixz_b & point masses)
    const addPointInertiaB = (m, r) => {
      const r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
      return [
        [m * (r2 - r[0] * r[0]), -m * r[0] * r[1],      -m * r[0] * r[2]],
        [-m * r[1] * r[0],       m * (r2 - r[1] * r[1]), -m * r[1] * r[2]],
        [-m * r[2] * r[0],       -m * r[2] * r[1],       m * (r2 - r[2] * r[2])]
      ];
    };
    const Ib_cg = [
      [p.Ixx_b, 0, -p.Ixz_b],
      [0, p.Iyy_b, 0],
      [-p.Ixz_b, 0, p.Izz_b]
    ];
    const Ib_shift = addPointInertiaB(p.m_b, r_cg_b_B);
    const If_shift = addPointInertiaB(p.m_f, r_Wf_B);
    const Ir_shift = addPointInertiaB(p.m_r, r_Wr_B);

    const I_comp_B = [
      [0, 0, 0],
      [0, 0, 0],
      [0, 0, 0]
    ];
    for (let i = 0; i < 3; i++) {
      for (let j = 0; j < 3; j++) {
        I_comp_B[i][j] = Ib_cg[i][j] + Ib_shift[i][j] + If_shift[i][j] + Ir_shift[i][j] + (i === j ? p.Ixx_f : 0);
        M[(3 + i) * N + (3 + j)] = I_comp_B[i][j];
      }
    }

    // Rotation-steer / rotation-suspension cross-couplings in Body B
    const J_Wf_delta_B = this._cross(e_lam_B, [r_Wf_B[0] - r_H_B[0], r_Wf_B[1] - r_H_B[1], r_Wf_B[2] - r_H_B[2]]);
    const rot_delta_B = [
      p.Izz_f * e_lam_B[0] + p.m_f * this._cross(r_Wf_B, J_Wf_delta_B)[0],
      p.Izz_f * e_lam_B[1] + p.m_f * this._cross(r_Wf_B, J_Wf_delta_B)[1],
      p.Izz_f * e_lam_B[2] + p.m_f * this._cross(r_Wf_B, J_Wf_delta_B)[2]
    ];
    const rot_sf_B = this._cross(r_Wf_B, dr_Wf_dsf_B).map(v => p.m_f * v);
    const rot_beta_B = this._cross(r_Wr_B, dr_Wr_dbeta_B).map(v => p.m_r * v);

    for (let i = 0; i < 3; i++) {
      M[(3 + i) * N + 6] = rot_delta_B[i];
      M[6 * N + (3 + i)] = rot_delta_B[i];

      M[(3 + i) * N + 7] = rot_sf_B[i];
      M[7 * N + (3 + i)] = rot_sf_B[i];

      M[(3 + i) * N + 8] = rot_beta_B[i];
      M[8 * N + (3 + i)] = rot_beta_B[i];
    }

    // Diagonal generalized inertias for steer, fork, swingarm, and wheel spins
    M[6 * N + 6] = p.Izz_f + p.m_f * this._dot(J_Wf_delta_B, J_Wf_delta_B);
    M[7 * N + 7] = p.m_f;
    M[8 * N + 8] = p.m_r * p.L_s * p.L_s;
    M[9 * N + 9] = p.Jyy_f;
    M[10 * N + 10] = p.Jyy_r;

    // 8. Generalized Force Vector Q (External + Coriolis + Gyro + Gravity + Suspension)
    // Centrifugal/Coriolis acceleration of composite CG in Body B -> Inertial I
    const a_cor_B = this._cross(omega_B, this._cross(omega_B, mr_tot_B));
    const a_cor_I = this._matVec(R_IB, a_cor_B);

    Q[0] = F_tire_f_I[0] + F_tire_r_I[0] + F_aero_I[0] - a_cor_I[0];
    Q[1] = F_tire_f_I[1] + F_tire_r_I[1] + F_aero_I[1] - a_cor_I[1];
    Q[2] = F_tire_f_I[2] + F_tire_r_I[2] + F_aero_I[2] - m_tot * p.g - a_cor_I[2];

    // Moments about swingarm pivot O_b in Inertial Frame
    const r_Pr_O_I = [r_Wr_I[0] + r_Pr_Wr_I[0], r_Wr_I[1] + r_Pr_Wr_I[1], r_Wr_I[2] + r_Pr_Wr_I[2]];
    const r_Pf_O_I = [r_Wf_I[0] + r_Pf_Wf_I[0], r_Wf_I[1] + r_Pf_Wf_I[1], r_Wf_I[2] + r_Pf_Wf_I[2]];
    const r_tot_cg_I = [
      (p.m_b * r_cg_b_I[0] + p.m_f * r_Wf_I[0] + p.m_r * r_Wr_I[0]) / m_tot,
      (p.m_b * r_cg_b_I[1] + p.m_f * r_Wf_I[1] + p.m_r * r_Wr_I[1]) / m_tot,
      (p.m_b * r_cg_b_I[2] + p.m_f * r_Wf_I[2] + p.m_r * r_Wr_I[2]) / m_tot
    ];

    const M_grav_I = this._cross(r_tot_cg_I, [0, 0, -m_tot * p.g]);
    const M_tire_r_O_I = this._cross(r_Pr_O_I, F_tire_r_I);
    const M_tire_f_O_I = this._cross(r_Pf_O_I, F_tire_f_I);
    const M_tires_I = [
      M_tire_f_O_I[0] + M_tire_r_O_I[0],
      M_tire_f_O_I[1] + M_tire_r_O_I[1],
      M_tire_f_O_I[2] + M_tire_r_O_I[2] + tireF.Mz * n_road_f[2] + tireR.Mz * n_road_r[2]
    ];

    // Wheel gyroscopic moments: -omega_frame x (Jyy * omega_wheel * n_hat)
    const L_wf = p.Jyy_f * omega_f;
    const L_wr = p.Jyy_r * omega_r;
    const M_gyro_f_I = this._cross([L_wf * n_f_I[0], L_wf * n_f_I[1], L_wf * n_f_I[2]], omega_F_I);
    const M_gyro_r_I = this._cross([L_wr * n_r_I[0], L_wr * n_r_I[1], L_wr * n_r_I[2]], omega_I);

    const M_ext_I = [
      M_grav_I[0] + M_tires_I[0] + M_gyro_f_I[0] + M_gyro_r_I[0] + M_aero_I[0],
      M_grav_I[1] + M_tires_I[1] + M_gyro_f_I[1] + M_gyro_r_I[1] + M_aero_I[1],
      M_grav_I[2] + M_tires_I[2] + M_gyro_f_I[2] + M_gyro_r_I[2] + M_aero_I[2]
    ];
    const M_ext_B = this._matTVec(R_IB, M_ext_I);
    const I_omega_B = this._matVec(I_comp_B, omega_B);
    const gyro_body_B = this._cross(omega_B, I_omega_B);

    Q[3] = M_ext_B[0] - gyro_body_B[0] + tauLean;
    Q[4] = M_ext_B[1] - gyro_body_B[1];
    Q[5] = M_ext_B[2] - gyro_body_B[2];

    // Steer axis generalized force Q[6]
    const r_Pf_H_I = [r_Pf_O_I[0] - r_H_I[0], r_Pf_O_I[1] - r_H_I[1], r_Pf_O_I[2] - r_H_I[2]];
    const tau_steer_tire = this._dot(this._cross(r_Pf_H_I, F_tire_f_I), e_lam_I) + tireF.Mz * this._dot(n_road_f, e_lam_I);
    const tau_steer_gyro = this._dot(M_gyro_f_I, e_lam_I);
    const tau_steer_grav = this._dot(this._cross(r_Wf_H_I, [0, 0, -p.m_f * p.g]), e_lam_I);
    Q[6] = tauSteer + tau_steer_tire + tau_steer_gyro + tau_steer_grav - p.c_steer * d_delta;

    // Front telescopic fork generalized force Q[7]
    const cf = d_sf >= 0 ? p.c_f_comp : p.c_f_reb;
    const F_susp_f = p.k_f * (sf + p.s_f0) + cf * d_sf;
    Q[7] = -this._dot(F_tire_f_I, e_lam_I) - p.m_f * p.g * e_lam_I[2] - F_susp_f;

    // Rear swingarm generalized torque Q[8]
    const cr = d_beta_s >= 0 ? p.c_r_comp : p.c_r_reb;
    const tau_susp_r = p.k_r_rot * (beta_s + p.beta_s_pre) + cr * d_beta_s;
    const tau_road_swing = this._dot(M_tire_r_O_I, n_r_I) - p.m_r * p.g * p.L_s * Math.cos(ang_s);
    Q[8] = tau_road_swing - tau_susp_r;

    // Wheel spin torques Q[9], Q[10]
    const tau_drive = this.drivetrain
      ? this.drivetrain.computeRearWheelTorque(omega_r, throttle)
      : Math.max(0, Math.min(1, throttle)) * 420.0;
    const tau_brk_f = Math.max(0, Math.min(1, brakeF)) * p.maxBrakeFront * Math.tanh(omega_f * 5.0);
    const tau_brk_r = Math.max(0, Math.min(1, brakeR)) * p.maxBrakeRear * Math.tanh(omega_r * 5.0);

    Q[9]  = -tau_brk_f - Reff_f * (tireF.Fx + F_rr_f);
    Q[10] = tau_drive - tau_brk_r - Reff_r * (tireR.Fx + F_rr_r);

    // 9. Solve M(q) * q_ddot = Q
    const q_ddot = this._solveLinearSystem(M, Q, N);

    ds[9]  = q_ddot[0]; // ax
    ds[10] = q_ddot[1]; // ay
    ds[11] = q_ddot[2]; // az
    ds[12] = q_ddot[3]; // dp
    ds[13] = q_ddot[4]; // dq
    ds[14] = q_ddot[5]; // dr
    ds[15] = q_ddot[6]; // dd_delta
    ds[16] = q_ddot[7]; // dd_sf
    ds[17] = q_ddot[8]; // dd_beta_s
    ds[18] = q_ddot[9]; // d_omega_f
    ds[19] = q_ddot[10];// d_omega_r

    this._latestTelemetry = {
      X, Y, Z,
      roadZ: roadR.Z,
      rollDeg: phi * 57.2958,
      pitchDeg: theta * 57.2958,
      yawDeg: psi * 57.2958,
      steerDeg: delta * 57.2958,
      forkCompMm: sf * 1000.0,
      swingarmDeg: beta_s * 57.2958,
      speed: Math.hypot(vx, vy),
      gear: this.drivetrain ? this.drivetrain.gear : 1,
      rpm: this.drivetrain ? Math.round(this.drivetrain.rpm) : 1300,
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
    if (this.drivetrain) {
      this.drivetrain.updateShiftLogic(dt, this.state[19], u.throttle ?? 0);
    }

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
    s0[6] = Math.max(-0.65, Math.min(0.65, s0[6]));
    s0[7] = Math.max(-0.02, Math.min(0.13, s0[7]));
    s0[8] = Math.max(-0.08, Math.min(0.22, s0[8]));

    this.telemetry = this._latestTelemetry;
    return this.telemetry;
  }
}
