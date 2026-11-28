/**
 * MotorcycleRiderLQR.js
 * Gain-Scheduled 6-State LQR + Pure Pursuit Path-Tracking Rider Controller
 * Compatible with Motorcycle11DOF and ME377_Simulator INI .txt format
 */

 import { LongitudinalRiderController } from './LongitudinalRiderController.js';
// Inside constructor: this.longitudinal = new LongitudinalRiderController(bikeModel, this.params);
// Inside loadFromText(): Object.assign(this.longitudinal.p, this.params);
// Inside update():
//   const longCmd = this.longitudinal.update(dt, state, goalSpeed);
//   return { tauSteer, tauLean: 0.0, throttle: longCmd.throttle, brakeF: longCmd.brakeF, brakeR: longCmd.brakeR,
//            debug: { station, goalSpeed, psi_e, e_la, L_la, targetX, targetY, K: Array.from(K) } };

export class MotorcycleRiderLQR {
  constructor(bikeModel, riderTxt = null) {
    this.bike = bikeModel;

    // Default rider & LQR synthesis parameters (overridable via INI .txt)
    this.params = {
      lookaheadMin: 4.5,      // [m] Minimum pure pursuit lookahead distance
      lookaheadGain: 0.45,    // [s] Speed-proportional lookahead gain
      vMinSchedule: 2.0,      // [m/s] Minimum speed bin for LQR schedule
      vMaxSchedule: 55.0,     // [m/s] Maximum speed bin for LQR schedule
      vStep: 1.5,             // [m/s] Quantization step for LQR gain table
      maxSteerTorque: 65.0,   // [N*m] Rider handlebar torque saturation

      // LQR State Weights Q = diag(q_phi, q_delta, q_dphi, q_ddelta, q_psie, q_ela)
      q_phi: 180.0,
      q_delta: 15.0,
      q_dphi: 12.0,
      q_ddelta: 2.5,
      q_psie: 45.0,
      q_ela: 22.0,

      // LQR Control Effort Weight R (steer torque penalty)
      r_steer: 0.15,

      // Longitudinal PI placeholders (ready for throttle/brake integration)
      kpSpeed: 0.18,
      kiSpeed: 0.04
    };

    // Default speed/offset profile matching ME377_Simulator [SPEED_PROFILE]
    this.speedProfile = [
      { station: 0.0, goalSpeed: 15.0, offset: 0.0 }
    ];

    this.gainSchedule = []; // Array of { v, K: Float64Array(6), L_la }
    this.speedIntegral = 0.0;
    this.lastStation = 0.0;

    if (riderTxt) {
      this.loadFromText(riderTxt);
    } else {
      this.synthesizeGainSchedule();
    }
  }

  /**
   * Parse ME377_Simulator INI-style driver/rider .txt file
   * Supports scalar key = value pairs and [SPEED_PROFILE] section
   */
  loadFromText(txt) {
    const lines = txt.split(/\r?\n/);
    let section = 'ROOT';
    const parsedProfile = [];

    for (let raw of lines) {
      const line = raw.split('#')[0].trim();
      if (!line) continue;

      if (line.startsWith('[') && line.endsWith(']')) {
        section = line.slice(1, -1).trim().toUpperCase();
        continue;
      }

      if (section === 'ROOT' || section === 'LQR_WEIGHTS') {
        const eqIdx = line.indexOf('=');
        if (eqIdx > 0) {
          const key = line.slice(0, eqIdx).trim();
          const val = parseFloat(line.slice(eqIdx + 1).trim());
          if (!Number.isNaN(val) && key in this.params) {
            this.params[key] = val;
          }
        }
      } else if (section === 'SPEED_PROFILE') {
        const parts = line.split(/[\s,]+/).map(Number);
        if (parts.length >= 2 && !parts.some(Number.isNaN)) {
          parsedProfile.push({
            station: parts[0],
            goalSpeed: parts[1],
            offset: parts[2] ?? 0.0
          });
        }
      }
    }

    if (parsedProfile.length > 0) {
      parsedProfile.sort((a, b) => a.station - b.station);
      this.speedProfile = parsedProfile;
    }

    // Re-synthesize LQR gain schedule whenever parameters update
    this.synthesizeGainSchedule();
  }

  /**
   * Extract equivalent Whipple geometric & inertial parameters from Motorcycle11DOF
   */
  _extractWhippleParams() {
    const bp = this.bike.p;
    const sinLam = Math.sin(bp.lambda);
    const cosLam = Math.cos(bp.lambda);

    // Rear contact patch X relative to swingarm pivot (nominal equilibrium)
    const x_r = -bp.L_s * Math.cos(bp.beta_s0);
    const z_pivot = (bp.R0_r + bp.rc_r) + bp.L_s * Math.sin(bp.beta_s0);

    // Front contact patch X and mechanical trail c
    const z_h_ground = z_pivot + bp.z_h;
    const x_steer_ground = bp.x_h + z_h_ground * Math.tan(bp.lambda);
    const x_f_contact = bp.x_h + (bp.L_f0 - bp.s_f0) * sinLam + bp.d_f * cosLam;

    const b = Math.max(0.8, x_f_contact - x_r);         // Wheelbase [m]
    const c = Math.max(0.02, x_steer_ground - x_f_contact); // Ground trail [m]

    // Rear frame + rider lumped parameters relative to rear contact patch
    const mr = bp.m_b + bp.m_r;
    const a = ((bp.m_b * (bp.x_cg_b - x_r)) + (bp.m_r * 0.0)) / mr;
    const hr = ((bp.m_b * (z_pivot + bp.z_cg_b)) + (bp.m_r * (bp.R0_r + bp.rc_r))) / mr;

    // Front frame parameters relative to rear contact patch
    const mf = bp.m_f;
    const xf = x_f_contact - x_r - 0.02;
    const hf = z_pivot + bp.z_h - 0.55 * (bp.L_f0 - bp.s_f0) * cosLam;
    const u = hf * cosLam - (b + c - xf) * sinLam; // Perpendicular CG offset from steer axis

    return {
      b, c, a, hr, xf, hf, u,
      mr, mf,
      lambda: bp.lambda,
      Rrw: bp.R0_r + bp.rc_r,
      Rfw: bp.R0_f + bp.rc_f,
      Jyy_r: bp.Jyy_r,
      Jyy_f: bp.Jyy_f,
      Ixx_r: bp.Ixx_b,
      Izz_f: bp.Izz_f,
      c_steer: bp.c_steer,
      g: bp.g
    };
  }

  /**
   * Build 6-state linearized Whipple + Pure Pursuit state-space matrices (A, B) at speed v
   * State: [phi, delta, d_phi, d_delta, psi_e, e_la]
   * Input: [tau_steer]
   */
  _buildLinearSystem(v, wp) {
    const { b, c, a, hr, xf, hf, u, mr, mf, lambda, Rrw, Rfw, Jyy_r, Jyy_f, Ixx_r, Izz_f, c_steer, g } = wp;
    const sinL = Math.sin(lambda);
    const cosL = Math.cos(lambda);

    // 1. Whipple 2x2 Mass Matrix M
    const M11 = Ixx_r + mr * hr * hr + mf * hf * hf;
    const M12 = mf * hf * u + Izz_f * sinL;
    const M22 = Izz_f + mf * u * u;
    const detM = M11 * M22 - M12 * M12;

    // 2. Whipple Velocity-Proportional Damping/Gyro Matrix (v * C1)
    const S_r = Jyy_r / Rrw;
    const S_f = Jyy_f / Rfw;
    const S_t = S_r + S_f;

    const C1_11 = 0.0;
    const C1_12 = (cosL / b) * (mr * a * hr + mf * xf * hf + (mf * hf * c) + S_t * hr + S_f * cosL);
    const C1_21 = -(cosL / b) * (S_f + S_r * sinL);
    const C1_22 = (cosL / b) * (mf * u * xf + S_f * sinL) + (c_steer / Math.max(0.5, v));

    // 3. Whipple Stiffness Matrix (g * K0 + v^2 * K2)
    const nu = (mf * u + mr * a * (c / b) + mf * xf * (c / b));
    const K0_11 = -(mr * hr + mf * hf);
    const K0_12 = nu;
    const K0_21 = nu;
    const K0_22 = -nu * sinL;

    const K2_11 = 0.0;
    const K2_12 = (cosL / b) * (mr * hr + mf * hf + S_t);
    const K2_21 = 0.0;
    const K2_22 = (cosL / b) * (mf * u + S_f * sinL);

    const K11 = g * K0_11 + v * v * K2_11;
    const K12 = g * K0_12 + v * v * K2_12;
    const K21 = g * K0_21 + v * v * K2_21;
    const K22 = g * K0_22 + v * v * K2_22;

    const D11 = v * C1_11;
    const D12 = v * C1_12;
    const D21 = v * C1_21;
    const D22 = v * C1_22;

    // Invert 2x2 M: M_inv = (1/detM) * [[M22, -M12], [-M12, M11]]
    const inv00 = M22 / detM, inv01 = -M12 / detM;
    const inv10 = -M12 / detM, inv11 = M11 / detM;

    // 6x6 A matrix (row-major flat Float64Array)
    const A = new Float64Array(36);
    // d(phi)/dt = d_phi
    A[0 * 6 + 2] = 1.0;
    // d(delta)/dt = d_delta
    A[1 * 6 + 3] = 1.0;

    // d(d_phi)/dt = -M_inv * K * [phi, delta] - M_inv * D * [d_phi, d_delta]
    A[2 * 6 + 0] = -(inv00 * K11 + inv01 * K21);
    A[2 * 6 + 1] = -(inv00 * K12 + inv01 * K22);
    A[2 * 6 + 2] = -(inv00 * D11 + inv01 * D21);
    A[2 * 6 + 3] = -(inv00 * D12 + inv01 * D22);

    // d(d_delta)/dt
    A[3 * 6 + 0] = -(inv10 * K11 + inv11 * K21);
    A[3 * 6 + 1] = -(inv10 * K12 + inv11 * K22);
    A[3 * 6 + 2] = -(inv10 * D11 + inv11 * D21);
    A[3 * 6 + 3] = -(inv10 * D12 + inv11 * D22);

    // Augmented Pure Pursuit Kinematics:
    // d(psi_e)/dt = (v * cosL / b) * delta + (c * cosL / b) * d_delta
    const k_psi_delta = (v * cosL) / b;
    const k_psi_ddelta = (c * cosL) / b;
    A[4 * 6 + 1] = k_psi_delta;
    A[4 * 6 + 3] = k_psi_ddelta;

    // d(e_la)/dt = v * psi_e + L_la * d(psi_e)/dt
    const L_la = this.params.lookaheadMin + this.params.lookaheadGain * v;
    A[5 * 6 + 1] = L_la * k_psi_delta;
    A[5 * 6 + 3] = L_la * k_psi_ddelta;
    A[5 * 6 + 4] = v;

    // 6x1 B matrix (Steer torque input tau_steer)
    const B = new Float64Array(6);
    B[2] = inv01;
    B[3] = inv11;

    return { A, B, L_la };
  }

  /**
   * Solve Continuous-Time Algebraic Riccati Equation (CARE):
   * A^T P + P A - P B R^-1 B^T P + Q = 0
   * Uses Hamiltonian Matrix Sign Function Iteration (fast & unconditionally convergent for stabilizable pairs)
   */
  _solveCARE(A, B, Q_diag, R_val) {
    const n = 6;
    const N = 12; // 2n x 2n Hamiltonian matrix H
    const H = new Float64Array(N * N);

    // Construct Hamiltonian H = [[A, -B R^-1 B^T], [-Q, -A^T]]
    const invR = 1.0 / R_val;
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        // Top-left: A
        H[i * N + j] = A[i * n + j];
        // Top-right: -B * R^-1 * B^T
        H[i * N + (j + n)] = -B[i] * invR * B[j];
        // Bottom-left: -Q
        H[(i + n) * N + j] = i === j ? -Q_diag[i] : 0.0;
        // Bottom-right: -A^T
        H[(i + n) * N + (j + n)] = -A[j * n + i];
      }
    }

    // Matrix Sign Iteration: Z_{k+1} = 0.5 * (Z_k + Z_k^-1)
    let Z = new Float64Array(H);
    for (let iter = 0; iter < 35; iter++) {
      const Zinv = this._invertMatrix(Z, N);
      if (!Zinv) break;
      let diff = 0.0;
      for (let idx = 0; idx < N * N; idx++) {
        const nextVal = 0.5 * (Z[idx] + Zinv[idx]);
        diff = Math.max(diff, Math.abs(nextVal - Z[idx]));
        Z[idx] = nextVal;
      }
      if (diff < 1e-10) break;
    }

    // Extract P from stable invariant subspace: [W11; W21] where W = Z - I
    // Solve W11 * P = W21 -> P = W11^-1 * W21 (Wait: (Z + I) * [I; P] = 0 => U12 * P = -U11)
    const U11 = new Float64Array(n * n);
    const U12 = new Float64Array(n * n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        U11[i * n + j] = Z[i * N + j] + (i === j ? 1.0 : 0.0);
        U12[i * n + j] = Z[i * N + (j + n)];
      }
    }

    // Solve least-squares / normal system for P: (U12^T U12) P = -U12^T U11
    const LHS = new Float64Array(n * n);
    const RHS = new Float64Array(n * n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        let sumL = 0.0, sumR = 0.0;
        for (let k = 0; k < n; k++) {
          sumL += U12[k * n + i] * U12[k * n + j];
          sumR -= U12[k * n + i] * U11[k * n + j];
        }
        LHS[i * n + j] = sumL;
        RHS[i * n + j] = sumR;
      }
    }

    const LHS_inv = this._invertMatrix(LHS, n);
    const P = new Float64Array(n * n);
    if (LHS_inv) {
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) {
          let sum = 0.0;
          for (let k = 0; k < n; k++) sum += LHS_inv[i * n + k] * RHS[k * n + j];
          P[i * n + j] = sum;
        }
      }
    }

    // Optimal LQR Gain K = R^-1 * B^T * P (1x6 row vector)
    const K = new Float64Array(n);
    for (let j = 0; j < n; j++) {
      let sum = 0.0;
      for (let i = 0; i < n; i++) sum += B[i] * P[i * n + j];
      K[j] = invR * sum;
    }

    return K;
  }

  /**
   * Gauss-Jordan matrix inversion for small dense matrices (N x N)
   */
  _invertMatrix(M, N) {
    const A = new Float64Array(M);
    const I = new Float64Array(N * N);
    for (let i = 0; i < N; i++) I[i * N + i] = 1.0;

    for (let col = 0; col < N; col++) {
      let pivot = col;
      let maxVal = Math.abs(A[col * N + col]);
      for (let row = col + 1; row < N; row++) {
        const val = Math.abs(A[row * N + col]);
        if (val > maxVal) { maxVal = val; pivot = row; }
      }
      if (maxVal < 1e-12) return null;

      if (pivot !== col) {
        for (let k = 0; k < N; k++) {
          [A[col * N + k], A[pivot * N + k]] = [A[pivot * N + k], A[col * N + k]];
          [I[col * N + k], I[pivot * N + k]] = [I[pivot * N + k], I[col * N + k]];
        }
      }

      const div = A[col * N + col];
      for (let k = 0; k < N; k++) {
        A[col * N + k] /= div;
        I[col * N + k] /= div;
      }

      for (let row = 0; row < N; row++) {
        if (row === col) continue;
        const factor = A[row * N + col];
        for (let k = 0; k < N; k++) {
          A[row * N + k] -= factor * A[col * N + k];
          I[row * N + k] -= factor * I[col * N + k];
        }
      }
    }
    return I;
  }

  /**
   * Pre-compute quantized LQR gain table across [vMinSchedule, vMaxSchedule]
   */
  synthesizeGainSchedule() {
    const wp = this._extractWhippleParams();
    const { vMinSchedule, vMaxSchedule, vStep, q_phi, q_delta, q_dphi, q_ddelta, q_psie, q_ela, r_steer } = this.params;
    const Q_diag = [q_phi, q_delta, q_dphi, q_ddelta, q_psie, q_ela];

    this.gainSchedule = [];
    for (let v = vMinSchedule; v <= vMaxSchedule + 1e-6; v += vStep) {
      const { A, B, L_la } = this._buildLinearSystem(v, wp);
      const K = this._solveCARE(A, B, Q_diag, r_steer);
      this.gainSchedule.push({ v, K, L_la });
    }
  }

  /**
   * Lookup/interpolate LQR gain vector K(v) from quantized schedule
   */
  _lookupGains(v) {
    const sched = this.gainSchedule;
    if (sched.length === 0) return { K: new Float64Array(6), L_la: this.params.lookaheadMin };
    if (v <= sched[0].v) return sched[0];
    if (v >= sched[sched.length - 1].v) return sched[sched.length - 1];

    const idx = Math.floor((v - sched[0].v) / this.params.vStep);
    const low = sched[Math.min(idx, sched.length - 1)];
    const high = sched[Math.min(idx + 1, sched.length - 1)];
    const alpha = (v - low.v) / Math.max(1e-6, high.v - low.v);

    const K = new Float64Array(6);
    for (let i = 0; i < 6; i++) {
      K[i] = low.K[i] + alpha * (high.K[i] - low.K[i]);
    }
    const L_la = low.L_la + alpha * (high.L_la - low.L_la);
    return { K, L_la };
  }

  /**
   * Query road centerline (ISO 8855: [{station, X, Y, Z}, ...]) at station s
   */
  _sampleRoadAtStation(roadPoints, targetS) {
    if (!roadPoints || roadPoints.length < 2) {
      return { X: targetS, Y: 0, heading: 0, curvature: 0 };
    }
    const maxS = roadPoints[roadPoints.length - 1].station;
    const s = Math.max(0, Math.min(maxS, targetS));

    let i = 0;
    while (i < roadPoints.length - 2 && roadPoints[i + 1].station < s) i++;

    const p0 = roadPoints[i];
    const p1 = roadPoints[i + 1];
    const ds = Math.max(1e-4, p1.station - p0.station);
    const t = (s - p0.station) / ds;

    const X = p0.X + t * (p1.X - p0.X);
    const Y = p0.Y + t * (p1.Y - p0.Y);
    const heading = Math.atan2(p1.Y - p0.Y, p1.X - p0.X);

    // Estimate local path curvature from adjacent segments
    let curvature = 0.0;
    if (i < roadPoints.length - 2) {
      const p2 = roadPoints[i + 2];
      const hNext = Math.atan2(p2.Y - p1.Y, p2.X - p1.X);
      let dHeading = hNext - heading;
      while (dHeading > Math.PI) dHeading -= 2 * Math.PI;
      while (dHeading < -Math.PI) dHeading += 2 * Math.PI;
      curvature = dHeading / ds;
    }

    return { X, Y, heading, curvature };
  }

  /**
   * Project current bike position (X, Y) onto road centerline to find closest station
   */
  _findClosestStation(roadPoints, X, Y) {
    if (!roadPoints || roadPoints.length < 2) return X;
    let bestDistSq = Infinity;
    let bestStation = 0;

    for (let i = 0; i < roadPoints.length - 1; i++) {
      const p0 = roadPoints[i];
      const p1 = roadPoints[i + 1];
      const dx = p1.X - p0.X;
      const dy = p1.Y - p0.Y;
      const lenSq = Math.max(1e-6, dx * dx + dy * dy);
      const t = Math.max(0, Math.min(1, ((X - p0.X) * dx + (Y - p0.Y) * dy) / lenSq));
      const projX = p0.X + t * dx;
      const projY = p0.Y + t * dy;
      const dSq = (X - projX) ** 2 + (Y - projY) ** 2;
      if (dSq < bestDistSq) {
        bestDistSq = dSq;
        bestStation = p0.station + t * (p1.station - p0.station);
      }
    }
    return bestStation;
  }

  /**
   * Lookup goal speed & lateral offset at station s from [SPEED_PROFILE]
   */
  _sampleSpeedProfile(station) {
    const prof = this.speedProfile;
    if (prof.length === 0) return { goalSpeed: 15.0, offset: 0.0 };
    if (station <= prof[0].station) return prof[0];
    if (station >= prof[prof.length - 1].station) return prof[prof.length - 1];

    for (let i = 0; i < prof.length - 1; i++) {
      if (station >= prof[i].station && station <= prof[i + 1].station) {
        const t = (station - prof[i].station) / Math.max(1e-4, prof[i + 1].station - prof[i].station);
        return {
          goalSpeed: prof[i].goalSpeed + t * (prof[i + 1].goalSpeed - prof[i].goalSpeed),
          offset: prof[i].offset + t * (prof[i + 1].offset - prof[i].offset)
        };
      }
    }
    return prof[prof.length - 1];
  }

  /**
   * Compute rider control inputs at 50 Hz (or 500 Hz)
   * Returns { tauSteer, tauLean, throttle, brakeF, brakeR, debug }
   */
  update(dt, state, roadPoints) {
    const [X, Y, , phi, , psi, delta, , , vx, vy, , p_rate, , , d_delta] = state;
    const v = Math.max(1.0, Math.hypot(vx, vy));

    // 1. Gain-scheduled LQR lookup
    const { K, L_la } = this._lookupGains(v);

    // 2. Path tracking geometry (closest station + lookahead point)
    const station = this._findClosestStation(roadPoints, X, Y);
    this.lastStation = station;
    const { goalSpeed, offset } = this._sampleSpeedProfile(station);

    const here = this._sampleRoadAtStation(roadPoints, station);
    const lookahead = this._sampleRoadAtStation(roadPoints, station + L_la);

    // Target point shifted left (+Y in ISO 8855) by goal lateral offset
    const targetX = lookahead.X - offset * Math.sin(lookahead.heading);
    const targetY = lookahead.Y + offset * Math.cos(lookahead.heading);

    // Heading error psi_e = psi - psi_path (wrapped to [-pi, pi])
    let psi_e = psi - here.heading;
    while (psi_e > Math.PI) psi_e -= 2 * Math.PI;
    while (psi_e < -Math.PI) psi_e += 2 * Math.PI;

    // Lookahead cross-track error e_la in vehicle horizontal heading frame
    const dx = targetX - X;
    const dy = targetY - Y;
    const e_la = -dx * Math.sin(psi) + dy * Math.cos(psi);

    // 3. LQR State Feedback Law: u = -K * x_aug
    const x_aug = [phi, delta, p_rate, d_delta, psi_e, e_la];
    let tauSteer = 0.0;
    for (let i = 0; i < 6; i++) {
      tauSteer -= K[i] * x_aug[i];
    }
    tauSteer = Math.max(-this.params.maxSteerTorque, Math.min(this.params.maxSteerTorque, tauSteer));

    // 4. Placeholder Longitudinal Speed Controller (ready for throttle/brake expansion)
    const speedErr = goalSpeed - v;
    this.speedIntegral = Math.max(-10.0, Math.min(10.0, this.speedIntegral + speedErr * dt));
    const accelCmd = this.params.kpSpeed * speedErr + this.params.kiSpeed * this.speedIntegral;

    const throttle = accelCmd > 0 ? Math.min(1.0, accelCmd) : 0.0;
    const brakeTotal = accelCmd < 0 ? Math.min(1.0, -accelCmd) : 0.0;

    return {
      tauSteer,
      tauLean: 0.0,
      throttle,
      brakeF: brakeTotal * 0.70,
      brakeR: brakeTotal * 0.30,
      debug: { station, goalSpeed, psi_e, e_la, L_la, K: Array.from(K) }
    };
  }
}
