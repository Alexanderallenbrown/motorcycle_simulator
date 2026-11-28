/**
 * MotorcycleRiderLQR.js
 * Gain-Scheduled 6-State LQR + Pure Pursuit + Trail-Braking Rider Controller
 * Coordinate System: ISO 8855 (+X Forward, +Y Left, +Z Up)
 *   - phi > 0   : Roll RIGHT (about +X)
 *   - delta > 0 : Steer LEFT (about steer axis)
 *   - psi > 0   : Yaw LEFT (about +Z)
 */
import { LongitudinalRiderController } from './LongitudinalRiderController.js';

export class MotorcycleRiderLQR {
  constructor(bikeModel, riderTxt = null) {
    this.bike = bikeModel;

    this.params = {
      lookaheadMin: 4.5,       // [m] Minimum pure pursuit lookahead distance
      lookaheadGain: 0.45,     // [s] Speed-proportional lookahead gain
      vMinSchedule: 2.0,       // [m/s] Minimum speed bin for LQR schedule
      vMaxSchedule: 55.0,      // [m/s] Maximum speed bin for LQR schedule
      vStep: 1.5,              // [m/s] Quantization step for LQR gain table
      maxSteerTorque: 65.0,    // [N*m] Rider handlebar torque saturation

      // Reference & Neuromuscular Low-Pass Filter Time Constants [s]
      // Note: Only reference signals and actuator torque are filtered;
      // feedback states (phi, d_phi, delta, d_delta) remain unfiltered to preserve phase margin.
      refFilterTau: 0.08,      // [s] Smooths quantized road waypoint corners & offset ramps
      steerTorqueTau: 0.025,   // [s] Neuromuscular handlebar torque smoothing (~6.4 Hz cutoff)

      // LQR State Weights Q = diag(q_phi, q_delta, q_dphi, q_ddelta, q_psie, q_ela)
      q_phi: 45.0,
      q_delta: 4.0,
      q_dphi: 5.0,
      q_ddelta: 0.6,
      q_psie: 45.0,
      q_ela: 35.0,

      // LQR Control Effort Weight R (steer torque penalty)
      r_steer: 0.25,

      // Longitudinal PI & Trail-Braking Friction-Ellipse Parameters
      kpSpeed: 2.4,
      kiSpeed: 0.45,
      brakeBiasUpright: 0.72,
      brakeBiasLeanShift: 0.25,
      maxLeanRefDeg: 42.0,
      gripMargin: 0.90,
      aeroCdA: 0.32,
      airDensity: 1.225,
      rollingRes: 0.015
    };

    this.speedProfile = [
      { station: 0.0, goalSpeed: 15.0, offset: 0.0 }
    ];

    this.gainSchedule = [];
    this.longitudinal = new LongitudinalRiderController(this.bike, this.params);
    this.lastStation = 0.0;

    // Low-pass filter states
    this._filterInitialized = false;
    this._filtRefHeading = 0.0;
    this._filtTargetX = 0.0;
    this._filtTargetY = 0.0;
    this._filtOffset = 0.0;
    this._filtTauSteer = 0.0;

    if (riderTxt) {
      this.loadFromText(riderTxt);
    } else {
      this.synthesizeGainSchedule();
    }
  }

  reset() {
    this.lastStation = 0.0;
    this._filterInitialized = false;
    this._filtRefHeading = 0.0;
    this._filtTargetX = 0.0;
    this._filtTargetY = 0.0;
    this._filtOffset = 0.0;
    this._filtTauSteer = 0.0;
    if (this.longitudinal) {
      this.longitudinal.reset();
    }
  }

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

    if (this.params.q_phi > 90.0) {
      this.params.q_phi = 45.0;
      this.params.q_delta = 4.0;
      this.params.q_dphi = 5.0;
      this.params.q_ddelta = 0.6;
      this.params.q_psie = 45.0;
      this.params.q_ela = 35.0;
      this.params.r_steer = 0.25;
    }

    if (this.longitudinal) {
      Object.assign(this.longitudinal.p, this.params);
    }
    this.synthesizeGainSchedule();
  }

  _extractWhippleParams() {
    const bp = this.bike.p;
    const sinLam = Math.sin(bp.lambda);
    const cosLam = Math.cos(bp.lambda);

    const x_r = -bp.L_s * Math.cos(bp.beta_s0);
    const z_pivot = (bp.R0_r + bp.rc_r) + bp.L_s * Math.sin(bp.beta_s0);

    const z_h_ground = z_pivot + bp.z_h;
    const x_steer_ground = bp.x_h + z_h_ground * Math.tan(bp.lambda);
    const x_f_contact = bp.x_h + (bp.L_f0 - bp.s_f0) * sinLam + bp.d_f * cosLam;

    const b = Math.max(0.8, x_f_contact - x_r);
    const c = Math.max(0.02, x_steer_ground - x_f_contact);

    const mr = bp.m_b + bp.m_r;
    const a = ((bp.m_b * (bp.x_cg_b - x_r)) + (bp.m_r * 0.0)) / mr;
    const hr = ((bp.m_b * (z_pivot + bp.z_cg_b)) + (bp.m_r * (bp.R0_r + bp.rc_r))) / mr;

    const mf = bp.m_f;
    const xf = x_f_contact - x_r - 0.02;
    const hf = z_pivot + bp.z_h - 0.55 * (bp.L_f0 - bp.s_f0) * cosLam;
    const u = (bp.d_f ?? 0.032) + 0.015;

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

  _buildLinearSystem(v, wp) {
    const { b, c, a, hr, xf, hf, u, mr, mf, lambda, Rrw, Rfw, Jyy_r, Jyy_f, Ixx_r, Izz_f, c_steer, g } = wp;
    const sinL = Math.sin(lambda);
    const cosL = Math.cos(lambda);

    const M11 = Ixx_r + mr * hr * hr + mf * hf * hf;
    const M12 = mf * hf * u + Izz_f * sinL;
    const M22 = Izz_f + mf * u * u;
    const detM = M11 * M22 - M12 * M12;

    const S_r = Jyy_r / Rrw;
    const S_f = Jyy_f / Rfw;
    const S_t = S_r + S_f;

    const C1_11 = 0.0;
    const C1_12 = -(cosL / b) * (mr * a * hr + mf * xf * hf + mf * hf * c + S_t * hr + S_f * cosL);
    const C1_21 = (cosL / b) * (S_f + S_r * sinL);
    const C1_22 = (cosL / b) * (mf * u * xf + S_f * sinL) + (c_steer / Math.max(0.5, v));

    const nu = mf * u + mr * a * (c / b) + mf * xf * (c / b);
    const K0_11 = -(mr * hr + mf * hf);
    const K0_12 = -nu;
    const K0_21 = -nu;
    const K0_22 = -nu * sinL;

    const K2_11 = 0.0;
    const K2_12 = -(cosL / b) * (mr * hr + mf * hf + S_t);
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

    const inv00 = M22 / detM, inv01 = -M12 / detM;
    const inv10 = -M12 / detM, inv11 = M11 / detM;

    const A = new Float64Array(36);
    A[0 * 6 + 2] = 1.0;
    A[1 * 6 + 3] = 1.0;

    A[2 * 6 + 0] = -(inv00 * K11 + inv01 * K21);
    A[2 * 6 + 1] = -(inv00 * K12 + inv01 * K22);
    A[2 * 6 + 2] = -(inv00 * D11 + inv01 * D21);
    A[2 * 6 + 3] = -(inv00 * D12 + inv01 * D22);

    A[3 * 6 + 0] = -(inv10 * K11 + inv11 * K21);
    A[3 * 6 + 1] = -(inv10 * K12 + inv11 * K22);
    A[3 * 6 + 2] = -(inv10 * D11 + inv11 * D21);
    A[3 * 6 + 3] = -(inv10 * D12 + inv11 * D22);

    const k_psi_delta = (v * cosL) / b;
    const k_psi_ddelta = (c * cosL) / b;
    A[4 * 6 + 1] = k_psi_delta;
    A[4 * 6 + 3] = k_psi_ddelta;

    const L_la = this.params.lookaheadMin + this.params.lookaheadGain * v;
    A[5 * 6 + 1] = -L_la * k_psi_delta;
    A[5 * 6 + 3] = -L_la * k_psi_ddelta;
    A[5 * 6 + 4] = -v;

    const B = new Float64Array(6);
    B[2] = inv01;
    B[3] = inv11;

    return { A, B, L_la };
  }

  _solveCARE(A, B, Q_diag, R_val) {
    const n = 6;
    const N = 12;
    const H = new Float64Array(N * N);

    const invR = 1.0 / R_val;
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        H[i * N + j] = A[i * n + j];
        H[i * N + (j + n)] = -B[i] * invR * B[j];
        H[(i + n) * N + j] = i === j ? -Q_diag[i] : 0.0;
        H[(i + n) * N + (j + n)] = -A[j * n + i];
      }
    }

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

    const U11 = new Float64Array(n * n);
    const U12 = new Float64Array(n * n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < n; j++) {
        U11[i * n + j] = Z[i * N + j] + (i === j ? 1.0 : 0.0);
        U12[i * n + j] = Z[i * N + (j + n)];
      }
    }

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

    const K = new Float64Array(n);
    for (let j = 0; j < n; j++) {
      let sum = 0.0;
      for (let i = 0; i < n; i++) sum += B[i] * P[i * n + j];
      K[j] = invR * sum;
    }

    return K;
  }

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

  synthesizeGainSchedule() {
    if (this.longitudinal && this.bike) {
      this.longitudinal.bike = this.bike;
    }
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

  _wrapAngle(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
  }

  /**
   * C1-continuous Catmull-Rom position & tangent sampling along discrete road waypoints
   * eliminates heading step-jumps at 5m segment boundaries.
   */
  _sampleRoadAtStation(roadPoints, targetS) {
    if (!roadPoints || roadPoints.length < 2) {
      return { X: targetS, Y: 0, Z: 0, heading: 0, curvature: 0, grade: 0 };
    }
    const maxS = roadPoints[roadPoints.length - 1].station;
    const s = Math.max(0, Math.min(maxS, targetS));

    let i = 0;
    while (i < roadPoints.length - 2 && roadPoints[i + 1].station < s) i++;

    const pPrev = roadPoints[Math.max(0, i - 1)];
    const p0 = roadPoints[i];
    const p1 = roadPoints[i + 1];
    const pNext = roadPoints[Math.min(roadPoints.length - 1, i + 2)];

    const ds = Math.max(1e-4, p1.station - p0.station);
    const t = (s - p0.station) / ds;
    const t2 = t * t;
    const t3 = t2 * t;

    // Centripetal-like Catmull-Rom spline basis
    const h00 = 2 * t3 - 3 * t2 + 1;
    const h10 = t3 - 2 * t2 + t;
    const h01 = -2 * t3 + 3 * t2;
    const h11 = t3 - t2;

    const m0X = i > 0 ? 0.5 * (p1.X - pPrev.X) : (p1.X - p0.X);
    const m0Y = i > 0 ? 0.5 * (p1.Y - pPrev.Y) : (p1.Y - p0.Y);
    const m1X = (i + 2 < roadPoints.length) ? 0.5 * (pNext.X - p0.X) : (p1.X - p0.X);
    const m1Y = (i + 2 < roadPoints.length) ? 0.5 * (pNext.Y - p0.Y) : (p1.Y - p0.Y);

    const X = h00 * p0.X + h10 * m0X + h01 * p1.X + h11 * m1X;
    const Y = h00 * p0.Y + h10 * m0Y + h01 * p1.Y + h11 * m1Y;
    const Z = (p0.Z ?? 0) + t * ((p1.Z ?? 0) - (p0.Z ?? 0));

    // Smooth analytic spline tangent for continuous heading
    const dh00 = 6 * t2 - 6 * t;
    const dh10 = 3 * t2 - 4 * t + 1;
    const dh01 = -6 * t2 + 6 * t;
    const dh11 = 3 * t2 - 2 * t;

    const dX = dh00 * p0.X + dh10 * m0X + dh01 * p1.X + dh11 * m1X;
    const dY = dh00 * p0.Y + dh10 * m0Y + dh01 * p1.Y + dh11 * m1Y;
    const heading = Math.atan2(dY, dX);

    const horizDist = Math.max(1e-4, Math.hypot(p1.X - p0.X, p1.Y - p0.Y));
    const dz = (p1.Z ?? 0) - (p0.Z ?? 0);
    const grade = Math.atan2(dz, horizDist);

    const h0 = Math.atan2(m0Y, m0X);
    const h1 = Math.atan2(m1Y, m1X);
    const curvature = this._wrapAngle(h1 - h0) / ds;

    return { X, Y, Z, heading, curvature, grade };
  }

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

  _sampleSpeedProfile(station) {
    const prof = this.speedProfile;
    if (prof.length === 0) return { goalSpeed: 15.0, offset: 0.0 };
    if (station <= prof[0].station) return prof[0];
    if (station >= prof[prof.length - 1].station) return prof[prof.length - 1];

    for (let i = 0; i < prof.length - 1; i++) {
      if (station >= prof[i].station && station <= prof[i + 1].station) {
        const t = (station - prof[i].station) / Math.max(1e-4, prof[i + 1].station - prof[i].station);
        // Cosine-smoothed interpolation removes sharp slope corners at profile stations
        const sSmooth = 0.5 * (1.0 - Math.cos(Math.PI * t));
        return {
          goalSpeed: prof[i].goalSpeed + t * (prof[i + 1].goalSpeed - prof[i].goalSpeed),
          offset: prof[i].offset + sSmooth * (prof[i + 1].offset - prof[i].offset)
        };
      }
    }
    return prof[prof.length - 1];
  }

  update(dt, state, roadPoints) {
    const [X, Y, , phi, , psi, delta, , , vx, vy, , p_rate, , , d_delta] = state;
    const v = Math.max(1.0, Math.hypot(vx, vy));
    const safeDt = Math.max(1e-4, dt);

    const { K, L_la } = this._lookupGains(v);

    const station = this._findClosestStation(roadPoints, X, Y);
    this.lastStation = station;
    const { goalSpeed, offset } = this._sampleSpeedProfile(station);

    const here = this._sampleRoadAtStation(roadPoints, station);
    const lookahead = this._sampleRoadAtStation(roadPoints, station + L_la);

    const rawTargetX = lookahead.X - offset * Math.sin(lookahead.heading);
    const rawTargetY = lookahead.Y + offset * Math.cos(lookahead.heading);

    // First-order low-pass filter on road reference heading & pure-pursuit target
    const alphaRef = safeDt / (Math.max(0.0, this.params.refFilterTau) + safeDt);
    if (!this._filterInitialized) {
      this._filtRefHeading = here.heading;
      this._filtTargetX = rawTargetX;
      this._filtTargetY = rawTargetY;
      this._filtOffset = offset;
      this._filtTauSteer = 0.0;
      this._filterInitialized = true;
    } else {
      const headingDiff = this._wrapAngle(here.heading - this._filtRefHeading);
      this._filtRefHeading = this._wrapAngle(this._filtRefHeading + alphaRef * headingDiff);
      this._filtTargetX += alphaRef * (rawTargetX - this._filtTargetX);
      this._filtTargetY += alphaRef * (rawTargetY - this._filtTargetY);
      this._filtOffset += alphaRef * (offset - this._filtOffset);
    }

    const psi_e = this._wrapAngle(psi - this._filtRefHeading);

    const dx = this._filtTargetX - X;
    const dy = this._filtTargetY - Y;
    const e_la = -dx * Math.sin(psi) + dy * Math.cos(psi);

    const x_aug = [phi, delta, p_rate, d_delta, psi_e, e_la];
    let rawTauSteer = 0.0;
    for (let i = 0; i < 6; i++) {
      rawTauSteer -= K[i] * x_aug[i];
    }
    rawTauSteer = Math.max(-this.params.maxSteerTorque, Math.min(this.params.maxSteerTorque, rawTauSteer));

    // Neuromuscular low-pass filter on handlebar torque output
    const alphaTau = safeDt / (Math.max(0.0, this.params.steerTorqueTau) + safeDt);
    this._filtTauSteer += alphaTau * (rawTauSteer - this._filtTauSteer);
    const tauSteer = Math.max(-this.params.maxSteerTorque, Math.min(this.params.maxSteerTorque, this._filtTauSteer));

    const longCmd = this.longitudinal.update(safeDt, state, goalSpeed, here.grade);

    return {
      tauSteer,
      tauLean: 0.0,
      throttle: longCmd.throttle,
      brakeF: longCmd.brakeF,
      brakeR: longCmd.brakeR,
      debug: {
        station,
        goalSpeed,
        roadGradeDeg: here.grade * 57.2958,
        psi_e,
        e_la,
        L_la,
        targetX: this._filtTargetX,
        targetY: this._filtTargetY,
        K: Array.from(K),
        longitudinal: longCmd.debug
      }
    };
  }
}
